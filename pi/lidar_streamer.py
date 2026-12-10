#!/usr/bin/env python3
"""Stream /scan as strict newline-delimited JSON; requires ROS 2 on the Pi."""
import argparse
import errno
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import shutil
import stat
import subprocess
import sys
import time


SERIAL_PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'


def has_publisher(node, topic):
    infos = node.get_publishers_info_by_topic(topic)
    if any(info.topic_type == 'sensor_msgs/msg/LaserScan' for info in infos):
        return True
    if infos:
        raise RuntimeError(f'{topic} has a publisher with a different message type; expected LaserScan')
    return False


def start_driver_if_needed(node, args):
    """Caller first gives ROS discovery time. Never open the serial port here.

    Keep a shared advisory lock in the detached ros2 launch process for its
    lifetime. Other copies of this streamer wait instead of launching again.
    Unrelated/manual launches do not honor this lock, so also check fuser.
    """
    if has_publisher(node, args.topic):
        return None
    if node.resolve_topic_name(args.topic) != '/scan':
        raise RuntimeError('Automatic A1 startup supports /scan only. For another topic, '
                           'start its publisher separately and use --no-start-driver.')
    serial = os.path.realpath(args.serial_port)
    if not os.path.exists(args.serial_port):
        raise RuntimeError(f'Lidar USB device not found: {args.serial_port}')
    if not stat.S_ISCHR(os.stat(serial).st_mode):
        raise RuntimeError(f'Lidar path is not a character device: {serial}')
    key = hashlib.sha256(serial.encode()).hexdigest()[:20]
    lock_path = Path('/tmp') / f'lidar-driver-{key}.lock'
    # Never unlink this lock: doing so could allow two independent locks.
    fd = os.open(lock_path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('Another automatic driver launch owns the lock; waiting for scans.',
                  file=sys.stderr, flush=True)
            return None
        if has_publisher(node, args.topic):
            return None
        fuser = shutil.which('fuser')
        if fuser is None:
            raise RuntimeError('fuser is required to check for an existing serial-port user. '
                               'Install psmisc on the Pi or start the driver manually.')
        check = subprocess.run([fuser, serial], stdout=subprocess.PIPE,
                               stderr=subprocess.PIPE, text=True, timeout=3)
        if check.returncode == 0:
            raise RuntimeError(f'Lidar port is already open (PID(s): {check.stdout.strip()}). '
                               'No second driver was started. Check ROS_DOMAIN_ID and the existing driver.')
        if check.returncode != 1 or check.stderr.strip():
            raise RuntimeError(f'Cannot verify serial-port ownership: {check.stderr.strip()}')
        ros2 = shutil.which('ros2')
        if ros2 is None:
            raise RuntimeError('ros2 command unavailable; source ROS and your ros2_ws setup first.')
        log_dir = Path.home() / '.ros' / 'log'
        log_dir.mkdir(parents=True, exist_ok=True)
        log_path = log_dir / f'lidar-autostart-{time.time_ns()}.log'
        command = [ros2, 'launch', 'sllidar_ros2', 'sllidar_a1_launch.py',
                   f'serial_port:={args.serial_port}', f'serial_baudrate:={args.serial_baudrate}']
        with log_path.open('xb') as log:
            process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True,
                                       pass_fds=(fd,))
        print(f'Started A1 driver (launch PID {process.pid}). Log: {log_path}. '
              'Driver stays running when the viewer closes.', file=sys.stderr, flush=True)
        return process
    finally:
        # Do not LOCK_UN: the child holds the same lock after this fd closes.
        os.close(fd)


def serialize_scan(msg):
    amin, step = float(msg.angle_min), float(msg.angle_increment)
    rmin, rmax = float(msg.range_min), float(msg.range_max)
    if not all(math.isfinite(v) for v in (amin, step, rmin, rmax)):
        raise ValueError('nonfinite scan metadata')
    if step == 0 or rmin < 0 or rmax <= rmin:
        raise ValueError('invalid angle increment or range limits')
    if not 1 <= len(msg.ranges) <= 100_000:
        raise ValueError('ranges must contain 1–100000 entries')
    values = []
    for reading in msg.ranges:
        value = float(reading)
        values.append(value if math.isfinite(value) and rmin <= value <= rmax else None)
    data = dict(timestamp=dict(sec=int(msg.header.stamp.sec), nanosec=int(msg.header.stamp.nanosec)),
                frame_id=msg.header.frame_id, angle_min=amin, angle_increment=step,
                range_min=rmin, range_max=rmax, ranges=values)
    line = json.dumps(data, allow_nan=False, separators=(',', ':')).encode('utf-8') + b'\n'
    if len(line) > 4_000_000:
        raise ValueError('serialized scan exceeds the viewer limit of 4 MB')
    return line


class LatestWriter:
    """Never interleave JSON lines; replace queued scans under backpressure."""
    def __init__(self, fd):
        self.fd = fd
        self.latest = None
        self.pending = None
        self.offset = 0

    def offer(self, line):
        self.latest = line

    def flush(self):
        # One nonblocking write per iteration; a partially written line must finish.
        if self.pending is None:
            self.pending, self.latest = self.latest, None
            self.offset = 0
        if self.pending is None:
            return
        try:
            written = os.write(self.fd, self.pending[self.offset:self.offset + 65536])
        except BlockingIOError:
            return
        if written == 0:
            raise BrokenPipeError('stdout closed')
        self.offset += written
        if self.offset == len(self.pending):
            self.pending = None
            self.offset = 0


def stdin_closed(fd):
    readable, _, _ = select.select([fd], [], [], 0)
    return bool(readable) and os.read(fd, 4096) == b''


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/scan')
    parser.add_argument('--no-start-driver', action='store_true',
                        help='Subscribe only; do not automatically launch the A1 driver')
    parser.add_argument('--serial-port', default=SERIAL_PORT)
    parser.add_argument('--serial-baudrate', type=int, default=115200)
    parser.add_argument('--discovery-wait', type=float, default=3,
                        help='Seconds to allow publisher discovery before automatic startup')
    parser.add_argument('--startup-timeout', type=float, default=25,
                        help='Seconds after discovery wait to receive a usable first scan')
    parser.add_argument('--ignore-stdin', action='store_true',
                        help='Do not stop on stdin EOF (for intentional standalone use)')
    args = parser.parse_args(argv)
    if (not math.isfinite(args.discovery_wait) or args.discovery_wait < 0
            or not math.isfinite(args.startup_timeout) or args.startup_timeout <= 0
            or args.serial_baudrate <= 0):
        parser.error('discovery wait must be finite and nonnegative; timeout and baud rate must be positive')
    # Reserve stdout exclusively for JSON, including ROS diagnostics.
    os.environ['RCUTILS_LOGGING_USE_STDOUT'] = '0'
    try:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import LaserScan
    except ImportError as exc:
        print(f'ROS imports unavailable: {exc}. Source /opt/ros/jazzy/setup.bash first.', file=sys.stderr)
        return 2

    stopping = False
    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True
    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    node = None
    initialized = False
    stdout_fd = sys.stdout.fileno()
    was_blocking = os.get_blocking(stdout_fd)
    received = 0
    last_received = time.monotonic()
    last_warning = last_received
    launched_driver = None
    try:
        # Disable rclpy signal handlers; the main loop owns bounded shutdown.
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        initialized = True
        node = rclpy.create_node(f'lidar_stream_{os.getpid()}')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        os.set_blocking(stdout_fd, False)
        writer = LatestWriter(stdout_fd)
        def callback(msg):
            nonlocal received, last_received, last_warning
            try:
                writer.offer(serialize_scan(msg))
                received += 1
                last_received = time.monotonic()
            except (ValueError, TypeError, OverflowError) as exc:
                now = time.monotonic()
                if now - last_warning > 5:
                    print(f'Skipping malformed scan: {exc}', file=sys.stderr, flush=True)
                    last_warning = now
        subscription = node.create_subscription(LaserScan, args.topic, callback, qos)
        watch_stdin = not args.ignore_stdin and not sys.stdin.isatty()
        print(f'Subscribed to {args.topic}; streaming JSON on stdout.', file=sys.stderr, flush=True)
        discovery_deadline = time.monotonic() + args.discovery_wait
        startup_deadline = discovery_deadline + args.startup_timeout
        startup_checked = False
        while not stopping and rclpy.ok():
            if watch_stdin and stdin_closed(sys.stdin.fileno()):
                break
            rclpy.spin_once(node, timeout_sec=0.02)
            if stopping:
                break
            writer.flush()
            now = time.monotonic()
            if not startup_checked and received == 0:
                if has_publisher(node, args.topic):
                    startup_checked = True
                    print('LaserScan publisher discovered; waiting for usable scans.',
                          file=sys.stderr, flush=True)
                elif now >= discovery_deadline:
                    startup_checked = True
                    if not args.no_start_driver:
                        launched_driver = start_driver_if_needed(node, args)
            if received == 0:
                if launched_driver is not None and launched_driver.poll() is not None:
                    raise RuntimeError(f'A1 launch exited with code {launched_driver.returncode}; '
                                       'see the driver log path printed above.')
                if now >= startup_deadline:
                    raise RuntimeError(f'No usable scans on {args.topic} before startup timeout. '
                                       'Check driver logs, ROS_DOMAIN_ID and serial-port ownership. '
                                       'Any automatically started driver was left running.')
            if now - last_received >= 5 and now - last_warning >= 10:
                print(f'No usable scans for {now - last_received:.0f}s '
                      f'({received} received). Check the existing driver and ROS_DOMAIN_ID.',
                      file=sys.stderr, flush=True)
                last_warning = now
        return 0
    except BrokenPipeError:
        return 0
    except OSError as exc:
        if exc.errno == errno.EPIPE:
            return 0
        print(f'Stream error: {exc}', file=sys.stderr)
        return 1
    except Exception as exc:
        print(f'Stream error: {exc}', file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if initialized:
            rclpy.try_shutdown()
        os.set_blocking(stdout_fd, was_blocking)
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())
