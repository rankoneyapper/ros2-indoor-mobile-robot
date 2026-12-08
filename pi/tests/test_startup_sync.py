"""Protocol tests with pipe-backed serial I/O, without motors or real USB."""
import importlib.util
import os
from pathlib import Path
import select
import sys
import types
import unittest
from unittest.mock import patch


def load_controller():
    source = Path(__file__).resolve().parents[1] / "teleop/wasd.py"
    spec = importlib.util.spec_from_file_location("wasd_under_test", source)
    module = importlib.util.module_from_spec(spec)
    # Tests inject the transport themselves; do not require pyserial installed.
    with patch.dict(sys.modules, {"serial": types.ModuleType("serial")}):
        spec.loader.exec_module(module)
    return module


wasd = load_controller()
STATE = (b"STATE 100 armed=0 | Left: target=0.0 rpm=0.0 pwm=0 count=0"
         b" | Right: target=0.0 rpm=0.0 pwm=0 count=0\n")


class Sink:
    error = None

    def __init__(self):
        self.lines = []

    def put(self, line):
        self.lines.append(line)


class PipeSerial:
    def __init__(self, reply):
        self.reader, self.writer = os.pipe()
        self.reply = reply
        self.writes = []

    def fileno(self):
        return self.reader

    def read(self, size):
        return os.read(self.reader, size)

    def inject(self, data):
        os.write(self.writer, data)

    def reset_input_buffer(self):
        while select.select([self.reader], [], [], 0)[0]:
            os.read(self.reader, 4096)

    def write(self, data):
        self.writes.append(data)
        if self.reply:
            self.inject(self.reply)
        return len(data)

    def close(self):
        os.close(self.reader)
        os.close(self.writer)


class StartupSyncTests(unittest.TestCase):
    def setUp(self):
        self.settings = patch.multiple(wasd, STARTUP_SETTLE=0.0, ACK_LIMIT=0.1)
        self.settings.start()
        self.port = None

    def tearDown(self):
        if self.port:
            self.port.close()
        self.settings.stop()

    def controller(self, reply):
        self.port = PipeSerial(reply)
        self.sink = Sink()
        return wasd.Controller(self.port, self.sink, self.sink)

    def test_old_error_before_ack_is_quarantined_without_arming(self):
        controller = self.controller(b"FAULT invalid command\nACK DISARM\n" + STATE)
        controller.synchronize()
        self.assertEqual(controller.phase, "idle")
        self.assertEqual(controller.target, (0, 0))
        self.assertTrue(controller.stationary)
        self.assertEqual(self.port.writes, [b"\nDISARM\n"])
        self.assertFalse(controller.pending)
        self.assertTrue(any("before disarm acknowledgement" in s for s in self.sink.lines))

    def test_unread_bytes_are_cleared_before_marker(self):
        controller = self.controller(b"ACK DISARM\n" + STATE)
        self.port.inject(b"garbage from earlier connection\n")
        controller.synchronize()
        self.assertEqual(controller.phase, "idle")

    def test_fault_after_ack_in_same_read_is_not_hidden(self):
        controller = self.controller(b"ACK DISARM\nFAULT invalid command\n")
        with self.assertRaisesRegex(wasd.Fault, "FAULT invalid command"):
            controller.synchronize()

    def test_no_ack_times_out_and_never_sends_motion(self):
        controller = self.controller(STATE)
        with self.assertRaisesRegex(wasd.Fault, "startup missing ACK DISARM"):
            controller.synchronize()
        self.assertEqual(self.port.writes, [b"\nDISARM\n"])

    def test_armed_state_after_disarm_ack_is_rejected(self):
        controller = self.controller(b"ACK DISARM\n" + STATE.replace(b"armed=0", b"armed=1"))
        with self.assertRaisesRegex(wasd.Fault, "unexpected armed state"):
            controller.synchronize()

    def test_ack_without_telemetry_still_has_state_timeout(self):
        controller = self.controller(b"ACK DISARM\n")
        controller.synchronize()
        self.assertEqual(controller.phase, "await_idle")
        with self.assertRaisesRegex(wasd.Fault, "missing STATE"):
            controller.check_health(controller.last_state + wasd.STATE_LIMIT + 0.01)

    def test_oversized_startup_line_is_rejected(self):
        controller = self.controller(b"X" * 513 + b"\nACK DISARM\n")
        with self.assertRaisesRegex(wasd.Fault, "oversize startup serial line"):
            controller.synchronize()

    def test_stale_ack_is_still_rejected_during_normal_operation(self):
        controller = self.controller(b"ACK DISARM\n" + STATE)
        controller.synchronize()
        with self.assertRaisesRegex(wasd.Fault, "unexpected ACK DISARM"):
            controller.receive("ACK DISARM")


if __name__ == "__main__":
    unittest.main()
