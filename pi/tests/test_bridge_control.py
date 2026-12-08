"""Motion-policy/serial tests without ROS or motors."""
import math
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "base"))
with patch.dict(sys.modules, {"serial": types.ModuleType("serial")}):
    import bridge_control as bridge


class Port:
    def __init__(self):
        self.writes = []

    def write(self, data):
        self.writes.append(data.decode().strip())
        return len(data)


class Display:
    def put(self, line):
        pass


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.patches = [patch.object(bridge, "CLOCK", lambda: self.now),
                        patch.dict(bridge.Controller.__init__.__globals__, {"CLOCK": lambda: self.now})]
        for item in self.patches:
            item.start()
            self.addCleanup(item.stop)
        self.port = Port()
        self.c = bridge.BridgeController(self.port, Display(), .0674, .110)
        self.c.phase = "idle"
        self.c.stationary = True

    def ack_all(self):
        while self.c.pending:
            self.c.receive(self.c.pending[0][0])

    def enable(self):
        self.assertTrue(self.c.enable(True))
        self.ack_all()

    def state(self, armed=1):
        self.c.receive(f"STATE 100 armed={armed} | Left: target=0 rpm=0 pwm=0 count=0"
                       " | Right: target=0 rpm=0 pwm=0 count=0")

    def test_disabled_commands_are_never_replayed(self):
        self.assertFalse(self.c.velocity(.05, 0))
        self.enable()
        self.c.heartbeat()
        self.assertEqual(self.port.writes[-1], "V 1 0.000000 0.000000")

    def test_enable_requires_stationary_idle_and_ack(self):
        self.c.stationary = False
        self.assertFalse(self.c.enable(True))
        self.c.stationary = True
        self.assertTrue(self.c.enable(True))
        self.assertFalse(self.c.velocity(.05, 0))
        self.ack_all()
        self.assertTrue(self.c.velocity(.05, 0))

    def test_forward_conversion(self):
        self.enable()
        self.c.velocity(.05, 0)
        expected = .05 * 60 / (math.pi * .0674)
        self.assertAlmostEqual(self.c.target[0], expected)
        self.assertEqual(self.c.target[0], self.c.target[1])

    def test_left_turn_signs(self):
        self.enable()
        self.c.velocity(0, .3)
        self.assertLess(self.c.target[0], 0)
        self.assertGreater(self.c.target[1], 0)

    def test_saturation_preserves_curvature(self):
        self.enable()
        self.c.velocity(1, 2)
        left, right = self.c.target
        self.assertAlmostEqual(right, 30)
        self.assertAlmostEqual(left / right, (1 - .110) / (1 + .110))

    def test_expired_command_sends_stop_and_zero_heartbeat(self):
        self.enable()
        self.c.velocity(.05, 0)
        self.c.heartbeat()
        self.ack_all()
        self.now += .1
        self.c.heartbeat()
        self.ack_all()
        self.now += .1
        self.c.heartbeat()
        self.ack_all()
        self.now += .101
        self.c.heartbeat()
        self.assertIn("STOP", self.port.writes)
        self.assertEqual(self.c.target, (0, 0))
        self.assertTrue(self.port.writes[-1].endswith("0.000000 0.000000"))

    def test_reverse_requires_stop_rest_and_fresh_command(self):
        self.enable()
        self.c.velocity(.05, 0)
        self.assertFalse(self.c.velocity(-.05, 0))
        self.assertEqual(self.port.writes[-1], "STOP")
        self.ack_all()
        self.assertFalse(self.c.velocity(-.05, 0))
        self.state()
        self.assertEqual(self.c.target, (0, 0))
        self.assertTrue(self.c.velocity(-.05, 0))

    def test_zero_uses_stop_and_blocks_restart_while_coasting(self):
        self.enable()
        self.c.velocity(.05, 0)
        self.c.velocity(0, 0)
        self.ack_all()
        self.assertEqual(self.c.phase, "coasting")
        self.assertFalse(self.c.velocity(.05, 0))

    def test_disarm_clears_target_and_requires_new_enable(self):
        self.enable()
        self.c.velocity(.05, 0)
        self.c.enable(False)
        self.ack_all()
        self.state(0)
        self.assertEqual(self.c.phase, "idle")
        self.assertEqual(self.c.target, (0, 0))
        self.assertFalse(self.c.velocity(.05, 0))

    def test_nonfinite_rejected(self):
        self.enable()
        for value in (float("nan"), float("inf")):
            with self.assertRaises(bridge.Fault):
                self.c.velocity(value, 0)

    def test_missing_ack_faults(self):
        self.c.enable(True)
        self.now += .301
        with self.assertRaisesRegex(bridge.Fault, "missing ACK ARM"):
            self.c.heartbeat()

    def test_missing_state_faults(self):
        self.now += .651
        with self.assertRaisesRegex(bridge.Fault, "missing STATE"):
            self.c.heartbeat()


if __name__ == "__main__":
    unittest.main()
