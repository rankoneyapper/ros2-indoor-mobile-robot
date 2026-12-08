#!/usr/bin/env python3
"""Terminal controller for WASD_V1. Requires POSIX, Python 3 and pyserial."""
import argparse
from collections import deque
import math
import os
import queue
import re
import select
import signal
import sys
import termios
import threading
import time

import serial

CLOCK = time.monotonic
PERIOD = 0.100
ACK_LIMIT = 0.300
STATE_LIMIT = 0.650
STARTUP_SETTLE = 2.0
DRIVE = {"w": (30, 30), "s": (-30, -30), "a": (-15, 15), "d": (15, -15)}
STATE = re.compile(
    r"STATE \d+ armed=([01])\s*\|\s*Left:\s+target=(\S+) rpm=(\S+)[^|]*"
    r"\|\s*Right:\s+target=(\S+) rpm=(\S+)(?:\s+.*)?"
)


class Fault(Exception):
    pass


class Sink:
    """Lossy bounded queue. Only its daemon thread touches the output device."""
    def __init__(self, fd=None, path=None):
        self.items = queue.Queue(512)
        self.dropped = 0
        self.error = None
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.run, args=(fd, path), daemon=True)
        self.thread.start()

    def put(self, line):
        try:
            prefix = f"[dropped {self.dropped} records] " if self.dropped else ""
            self.items.put_nowait(prefix + line)
            self.dropped = 0
        except queue.Full:
            self.dropped += 1

    def run(self, fd, path):
        try:
            if path is not None:
                fd = os.open(path, os.O_APPEND | os.O_CREAT | os.O_WRONLY, 0o600)
            while not self.done.is_set() or not self.items.empty():
                try:
                    data = (self.items.get(timeout=0.05) + "\n").encode()
                except queue.Empty:
                    continue
                while data:
                    data = data[os.write(fd, data):]
        except OSError as exc:
            self.error = str(exc)
        finally:
            if path is not None and fd is not None:
                os.close(fd)


class Keyboard:
    """Incremental ANSI parser. Fragmented sequences stay suppressed across reads."""
    def __init__(self):
        self.mode = "plain"
        self.tail = b""
        self.mouse = 0

    def feed(self, data):
        keys = []
        for b in data:
            if b == 3:
                return ["q"]
            if self.mode == "paste":
                self.tail = (self.tail + bytes([b]))[-6:]
                if self.tail == b"\x1b[201~":
                    self.mode = "plain"
            elif self.mouse:
                self.mouse -= 1
            elif self.mode == "string":
                if b == 7 or (self.tail == b"\x1b" and b == 92):
                    self.mode = "plain"
                self.tail = bytes([b])
            elif b == 27:
                self.mode = "esc"
            elif self.mode == "esc":
                if b in b"[O":
                    self.mode, self.tail = "csi", b""
                elif b in b"]PX^_":
                    self.mode, self.tail = "string", b""
                elif not 32 <= b <= 47:
                    self.mode = "plain"
            elif self.mode == "csi":
                if b == 91 and not self.tail:  # Linux console ESC [[A through [[E
                    self.tail = b"["
                elif 64 <= b <= 126:
                    self.mode = "paste" if self.tail == b"200" and b == 126 else "plain"
                    if not self.tail and b == 77:
                        self.mouse = 3
                    self.tail = b""
                else:
                    self.tail = (self.tail + bytes([b]))[:8]
            else:
                keys.append(chr(b).lower())
        return keys


class Controller:
    def __init__(self, port, display, log):
        self.port, self.display, self.log = port, display, log
        self.phase = "sync"
        self.pending = deque()
        self.rx = bytearray()
        self.keyboard = Keyboard()
        self.target = (0, 0)
        self.seq = 0
        self.expiry = self.next_frame = 0.0
        self.last_state = CLOCK()
        self.stationary = False
        self.quitting = False
        self.partial_possible = False

    def record(self, message, show=False):
        if self.log:
            self.log.put(f"{time.time():.6f} mono={CLOCK():.6f} {message}")
        if show:
            self.display.put(message)

    def write(self, line, emergency=False):
        # A leading delimiter during cleanup terminates any failed partial write.
        data = (("\n" if self.partial_possible else "") + line + "\n").encode("ascii")
        start = CLOCK()
        self.partial_possible = True
        if self.port.write(data) != len(data):
            raise Fault("partial serial write")
        end = CLOCK()
        self.partial_possible = False
        self.record(f"TX {line} start={start:.6f} end={end:.6f}")
        if not emergency:
            ack = "ACK " + " ".join(line.split()[:2])
            self.pending.append((ack, start))

    def stop(self):
        self.target = (0, 0)
        self.expiry = 0
        if self.phase == "enabled":
            self.phase = "stopping"
            self.write("STOP")
            self.next_frame = CLOCK()

    def keys(self, data):
        keys = self.keyboard.feed(data)
        if "q" in keys:
            self.quitting = True
        elif " " in keys or "x" in keys:
            self.stop()
        elif self.phase == "idle" and "e" in keys and self.stationary:
            self.write("ARM")
            self.phase = "arming"
        elif self.phase == "enabled":
            for key in keys:
                if key in DRIVE:
                    target = DRIVE[key]
                    if any(a*b < 0 for a, b in zip(self.target, target)):
                        self.stop()
                        break
                    self.target = target
                    self.expiry = CLOCK() + 2.0

    def receive(self, line):
        self.record("RX " + line, line.startswith("STATE "))
        if line.startswith(("READY", "ERR", "FAULT")):
            raise Fault(line)
        if line.startswith("ACK "):
            if not self.pending or self.pending[0][0] != line:
                raise Fault("unexpected " + line)
            if CLOCK() - self.pending.popleft()[1] >= ACK_LIMIT:
                raise Fault("late " + line)
            if line == "ACK DISARM":
                self.phase = "await_idle"
            elif line == "ACK ARM":
                self.phase = "enabled"
                self.next_frame = CLOCK()
                self.record("Enabled and stationary.", True)
            elif line == "ACK STOP":
                self.phase = "coasting"
            return
        match = STATE.fullmatch(line)
        if not match:
            raise Fault("unexpected serial line " + repr(line))
        armed, lt, lv, rt, rv = match.groups()
        values = tuple(map(float, (lt, lv, rt, rv)))
        if not all(map(math.isfinite, values)):
            raise Fault("nonfinite telemetry")
        self.last_state = CLOCK()
        self.stationary = all(v == 0 for v in values)
        if self.phase in ("enabled", "stopping", "coasting") and armed != "1":
            raise Fault("firmware disarmed")
        if self.phase in ("await_idle", "idle") and armed != "0":
            raise Fault("unexpected armed state")
        if self.phase == "await_idle":
            self.phase = "idle"
            self.record("Disarmed. Press E when stationary to enable.", True)
        elif self.phase == "coasting" and self.stationary:
            self.phase = "enabled"

    def check_health(self, now):
        if self.pending and now - self.pending[0][1] >= ACK_LIMIT:
            raise Fault("missing " + self.pending[0][0])
        if now - self.last_state >= STATE_LIMIT:
            raise Fault("missing STATE")
        if self.log and self.log.error:
            raise Fault("log error " + self.log.error)
        live = self.phase in ("enabled", "stopping", "coasting")
        if live and now - self.next_frame > 0.120:
            raise Fault("heartbeat scheduler late")
        return live

    def synchronize(self):
        """Establish a disarmed stream boundary before normal strict parsing.

        Opening USB can expose old replies, boot messages or an unfinished
        command. Only this bounded, pre-arm phase quarantines those bytes.
        After ACK DISARM, all messages use the normal strict parser again.
        """
        self.record("Synchronizing USB; motors remain disarmed. Do not press keys yet.", True)
        settling_until = CLOCK() + STARTUP_SETTLE
        while CLOCK() < settling_until:
            if self.quitting:
                return
            ready, _, _ = select.select(
                [self.port.fileno()], [], [], min(0.02, max(0, settling_until - CLOCK()))
            )
            if ready:
                data = self.port.read(4096)
                if not data:
                    raise Fault("serial disconnected during startup")
                self.record("SYNC settling bytes " + repr(data))

        if self.quitting:
            return
        self.port.reset_input_buffer()
        self.rx.clear()
        # A leading newline terminates a possible old partial command.
        # Its error reply, if any, must precede the new ACK DISARM marker.
        self.partial_possible = True
        self.write("DISARM")
        deadline = self.pending[0][1] + ACK_LIMIT

        while self.phase == "sync":
            if self.quitting:
                return
            remaining = deadline - CLOCK()
            if remaining <= 0:
                raise Fault("startup missing ACK DISARM")
            ready, _, _ = select.select([self.port.fileno()], [], [], min(0.02, remaining))
            if not ready:
                continue
            data = self.port.read(4096)
            if not data:
                raise Fault("serial disconnected during startup")
            self.rx.extend(data)
            while b"\n" in self.rx:
                raw, _, self.rx = self.rx.partition(b"\n")
                if len(raw) > 512:
                    raise Fault("oversize startup serial line")
                if self.phase == "sync":
                    if raw.rstrip(b"\r") != b"ACK DISARM":
                        self.record("SYNC before disarm acknowledgement " + repr(raw))
                        continue
                    self.last_state = CLOCK()
                # Strict again immediately after the acknowledgement, including
                # subsequent lines delivered in the same USB read.
                self.receive(raw.rstrip(b"\r").decode("ascii"))
            if len(self.rx) > 512:
                raise Fault("oversize startup serial line")

    def run(self, fd):
        self.synchronize()
        if self.quitting:
            return
        # Never interpret drive/enable keys typed while startup was settling.
        termios.tcflush(fd, termios.TCIFLUSH)
        while not self.quitting:
            now = CLOCK()
            live = self.check_health(now)
            if self.expiry and now >= self.expiry:
                self.stop()
            delay = max(0, min(0.02, self.next_frame - now)) if live else 0.02
            ready, _, _ = select.select([fd, self.port.fileno()], [], [], delay)
            self.check_health(CLOCK())
            if fd in ready:
                try:
                    data = os.read(fd, 1024)
                except BlockingIOError:
                    continue
                if not data or len(data) == 1024:
                    raise Fault("keyboard disconnected or input overflow")
                if self.expiry and CLOCK() >= self.expiry:
                    self.stop()
                self.keys(data)
            if self.quitting:
                break
            if self.port.fileno() in ready:
                data = self.port.read(4096)
                if not data:
                    raise Fault("serial disconnected")
                self.rx.extend(data)
                while b"\n" in self.rx:
                    raw, _, self.rx = self.rx.partition(b"\n")
                    if len(raw) > 512:
                        raise Fault("oversize serial line")
                    self.receive(raw.rstrip(b"\r").decode("ascii"))
                if len(self.rx) > 512:
                    raise Fault("oversize serial line")
            now = CLOCK()
            if self.expiry and now >= self.expiry:
                self.stop()
            if self.check_health(now) and not self.quitting and now >= self.next_frame:
                self.seq += 1
                left, right = self.target
                self.write(f"V {self.seq} {left} {right}")
                self.next_frame = now + PERIOD


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--log", metavar="PATH", help="append timestamped protocol trace")
    args = parser.parse_args()
    fd = None
    display = Sink(fd=1)
    log = Sink(path=args.log) if args.log else None
    controller = port = saved = None
    interrupted = False
    status = 0

    def shutdown(*_):
        nonlocal interrupted
        interrupted = True
        if controller:
            controller.quitting = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, shutdown)
    try:
        fd = os.open(os.ttyname(sys.stdin.fileno()), os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
        saved = termios.tcgetattr(fd)
        settings = termios.tcgetattr(fd)
        settings[3] &= ~(termios.ICANON | termios.ECHO | termios.IEXTEN | termios.ISIG)
        settings[0] &= ~(termios.IXON | termios.IXOFF)
        settings[6][termios.VMIN] = 1
        settings[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        termios.tcflush(fd, termios.TCIFLUSH)
        port = serial.Serial(args.port, 115200, timeout=0, write_timeout=0.040, exclusive=True)
        controller = Controller(port, display, log)
        if not interrupted:
            controller.run(fd)
    except Exception as exc:
        msg = f"Controller stopped: {exc}"
        display.put(msg)
        if log:
            log.put(f"{time.time():.6f} mono={CLOCK():.6f} ERROR {msg}")
        status = 1
    finally:
        if controller:
            for line in ("STOP", "DISARM"):
                try:
                    controller.write(line, emergency=True)
                except Exception as exc:
                    controller.record(f"ERROR sending {line}: {exc}", True)
                    status = 1
        try:
            if saved is not None:
                termios.tcsetattr(fd, termios.TCSANOW, saved)
                termios.tcflush(fd, termios.TCIFLUSH)
        finally:
            if fd is not None:
                os.close(fd)
            if port:
                port.close()
            for sink in (display, log):
                if sink:
                    sink.done.set()
                    sink.thread.join(timeout=0.15)
    return status


if __name__ == "__main__":
    sys.exit(main())

