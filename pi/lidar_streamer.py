#!/usr/bin/env python3
"""Stream /scan as strict newline-delimited JSON; requires ROS 2 on the Pi."""
import argparse
import errno
import json
import math
import os
import select
import signal
import sys
import time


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
    parser.add_argument('--ignore-stdin', action='store_true',
                        help='Do not stop on stdin EOF (for intentional standalone use)')
    args = parser.parse_args(argv)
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
        while not stopping and rclpy.ok():
            if watch_stdin and stdin_closed(sys.stdin.fileno()):
                break
            rclpy.spin_once(node, timeout_sec=0.02)
            if stopping:
                break
            writer.flush()
            now = time.monotonic()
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
