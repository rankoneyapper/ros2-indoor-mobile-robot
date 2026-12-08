"""Pure encoder parsing and planar differential-drive integration; no ROS imports."""
from dataclasses import dataclass
import math
import re


PATTERN = re.compile(
    r"STATE (\d+) armed=([01])\s*\|\s*Left:\s*"
    r"target=(\S+) rpm=(\S+) pwm=(\d+) count=(-?\d+)\s*\|\s*Right:\s*"
    r"target=(\S+) rpm=(\S+) pwm=(\d+) count=(-?\d+)"
)


@dataclass(frozen=True)
class Feedback:
    milliseconds: int
    armed: bool
    left_count: int
    right_count: int
    left_target: float
    right_target: float


def parse_feedback(line):
    match = PATTERN.fullmatch(line.strip())
    if not match:
        raise ValueError("Unexpected STATE format")
    ms, armed, lt, lv, lp, lc, rt, rv, rp, rc = match.groups()
    floats = tuple(map(float, (lt, lv, rt, rv)))
    if not all(math.isfinite(v) for v in floats):
        raise ValueError("Nonfinite feedback")
    ms, lc, rc = int(ms), int(lc), int(rc)
    if not 0 <= ms < 2**32 or any(not -2**31 <= c < 2**31 for c in (lc, rc)):
        raise ValueError("Feedback integer outside firmware range")
    if any(not 0 <= int(p) <= 255 for p in (lp, rp)):
        raise ValueError("PWM outside 8-bit range")
    return Feedback(ms, armed == "1", lc, rc, floats[0], floats[2])


def signed_delta(current, previous):
    return (current - previous + 2**31) % 2**32 - 2**31


class EncoderOdometry:
    def __init__(self, diameter=0.066, separation=0.119,
                 left_cpr=367.5, right_cpr=367.4):
        values = (diameter, separation, left_cpr, right_cpr)
        if any(not math.isfinite(v) or v <= 0 for v in values):
            raise ValueError("Geometry and encoder scales must be positive and finite")
        self.separation = separation
        self.left_scale = math.pi * diameter / left_cpr
        self.right_scale = math.pi * diameter / right_cpr
        self.left_cpr, self.right_cpr = left_cpr, right_cpr
        self.x = self.y = self.yaw = 0.0
        self.linear = self.angular = 0.0
        self.previous = None

    def update(self, feedback):
        previous = self.previous
        if previous is None:
            self.previous = feedback
            return "baseline"
        elapsed_ms = (feedback.milliseconds - previous.milliseconds) % 2**32
        if elapsed_ms == 0:
            return "duplicate"
        # A device restart appears as a large unsigned time jump. Preserve pose,
        # explicitly rebase counts and never interpret reset counts as travel.
        if elapsed_ms > 5000:
            self.previous = feedback
            self.linear = self.angular = 0.0
            return "rebased"
        dt = elapsed_ms / 1000.0
        left = signed_delta(feedback.left_count, previous.left_count)
        right = signed_delta(feedback.right_count, previous.right_count)
        # Broad corruption/reset guard, not a calibrated mechanical speed limit.
        if abs(left) > 5 * self.left_cpr * dt + 8 or abs(right) > 5 * self.right_cpr * dt + 8:
            raise ValueError("Implausible encoder jump; verify firmware/reset/scale")
        dl, dr = left * self.left_scale, right * self.right_scale
        distance = (dl + dr) / 2.0
        turn = (dr - dl) / self.separation
        half = turn / 2.0
        sinc = math.sin(half) / half if abs(half) > 1e-8 else 1.0
        self.x += distance * sinc * math.cos(self.yaw + half)
        self.y += distance * sinc * math.sin(self.yaw + half)
        self.yaw = math.atan2(math.sin(self.yaw + turn), math.cos(self.yaw + turn))
        self.linear, self.angular = distance / dt, turn / dt
        self.previous = feedback
        return "integrated"
