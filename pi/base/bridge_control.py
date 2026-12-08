"""ROS-independent command policy using the existing strict serial controller."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "teleop"))
from wasd import Controller, Fault, CLOCK, PERIOD


class BridgeController(Controller):
    def __init__(self, port, display, diameter, separation, max_rpm=30.0,
                 command_timeout=0.3):
        super().__init__(port, display, None)
        if any(not math.isfinite(v) or v <= 0 for v in
               (diameter, separation, max_rpm, command_timeout)):
            raise ValueError("Geometry, speed limit and timeout must be positive/finite")
        if max_rpm > 30 or command_timeout > 0.5:
            raise ValueError("Initial bridge limits: max_rpm <= 30, timeout <= 0.5 s")
        self.diameter, self.separation = diameter, separation
        self.max_rpm, self.command_timeout = max_rpm, command_timeout

    def enable(self, enabled):
        # An accepted request is asynchronous: ACK and STATE confirm it later.
        if enabled:
            if self.phase != "idle" or not self.stationary:
                return False
            self.target = (0, 0)
            self.expiry = 0
            self.write("ARM")
            self.phase = "arming"
        else:
            self.target = (0, 0)
            self.expiry = 0
            self.write("DISARM")
            self.phase = "disarming"
        return True

    def velocity(self, linear, angular):
        if not all(math.isfinite(v) for v in (linear, angular)):
            raise Fault("Nonfinite cmd_vel")
        if self.phase != "enabled":
            return False  # Never store commands for replay after enable/stop.
        factor = 60.0 / (math.pi * self.diameter)
        target = ((linear - angular * self.separation / 2) * factor,
                  (linear + angular * self.separation / 2) * factor)
        if not all(math.isfinite(v) for v in target):
            raise Fault("cmd_vel conversion overflow")
        peak = max(abs(v) for v in target)
        if peak > self.max_rpm:
            target = tuple(v * self.max_rpm / peak for v in target)
        if target == (0, 0) or any(a * b < 0 for a, b in zip(self.target, target)):
            self.stop()
            return False  # Need a fresh command once STATE confirms rest.
        self.target = target
        self.expiry = CLOCK() + self.command_timeout
        return True

    def heartbeat(self):
        now = CLOCK()
        live = self.check_health(now)
        if self.expiry and now >= self.expiry:
            self.stop()
        if live and now >= self.next_frame:
            self.seq += 1
            left, right = self.target
            self.write(f"V {self.seq} {left:.6f} {right:.6f}")
            self.next_frame = now + PERIOD
