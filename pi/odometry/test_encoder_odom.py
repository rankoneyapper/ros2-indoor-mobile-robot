import math
import unittest
from encoder_odom import EncoderOdometry, Feedback, parse_feedback, signed_delta


def feedback(ms, left, right):
    return Feedback(ms, False, left, right, 0.0, 0.0)


class EncoderTests(unittest.TestCase):
    def test_existing_counts_are_baseline_not_motion(self):
        model = EncoderOdometry()
        self.assertEqual(model.update(feedback(100, -8, 20)), "baseline")
        self.assertEqual((model.x, model.y, model.yaw), (0, 0, 0))

    def test_straight_distance_and_device_time_velocity(self):
        model = EncoderOdometry(left_cpr=100, right_cpr=100)
        model.update(feedback(100, 10, 20))
        model.update(feedback(1100, 110, 120))
        self.assertAlmostEqual(model.x, math.pi * .066)
        self.assertAlmostEqual(model.linear, math.pi * .066)
        self.assertAlmostEqual(model.yaw, 0)

    def test_turn_left_has_positive_yaw_and_no_translation(self):
        model = EncoderOdometry(left_cpr=100, right_cpr=100)
        model.update(feedback(0, 0, 0))
        model.update(feedback(1000, -10, 10))
        self.assertGreater(model.yaw, 0)
        self.assertAlmostEqual(model.x, 0)
        self.assertAlmostEqual(model.y, 0)

    def test_arc_not_just_midpoint_approximation(self):
        model = EncoderOdometry(diameter=1 / math.pi, separation=1,
                                left_cpr=100, right_cpr=100)
        model.update(feedback(0, 0, 0))
        model.update(feedback(1000, 0, 100))
        self.assertAlmostEqual(model.x, .5 * math.sin(1))
        self.assertAlmostEqual(model.y, .5 * (1 - math.cos(1)))

    def test_backward_is_negative_x(self):
        model = EncoderOdometry(left_cpr=100, right_cpr=100)
        model.update(feedback(0, 0, 0))
        model.update(feedback(1000, -100, -100))
        self.assertLess(model.x, 0)
        self.assertLess(model.linear, 0)

    def test_device_time_wrap_is_not_reset(self):
        model = EncoderOdometry()
        model.update(feedback(2**32 - 100, 0, 0))
        self.assertEqual(model.update(feedback(100, 10, 10)), "integrated")
        self.assertGreater(model.x, 0)

    def test_device_restart_does_not_jump_pose(self):
        model = EncoderOdometry()
        model.update(feedback(10000, 200, 300))
        self.assertEqual(model.update(feedback(100, 0, 0)), "rebased")
        self.assertEqual(model.x, 0)

    def test_counter_wrap(self):
        self.assertEqual(signed_delta(-2**31, 2**31 - 1), 1)
        self.assertEqual(signed_delta(2**31 - 1, -2**31), -1)

    def test_duplicate_does_not_consume_counts(self):
        model = EncoderOdometry()
        model.update(feedback(100, 0, 0))
        self.assertEqual(model.update(feedback(100, 2, 2)), "duplicate")
        model.update(feedback(300, 2, 2))
        self.assertGreater(model.x, 0)

    def test_implausible_jump_is_rejected_before_pose_changes(self):
        model = EncoderOdometry()
        model.update(feedback(0, 0, 0))
        with self.assertRaises(ValueError):
            model.update(feedback(200, 100000, 100000))
        self.assertEqual(model.x, 0)

    def test_parse_current_firmware(self):
        parsed = parse_feedback(
            "STATE 154041 armed=0 | Left: target=0.0 rpm=0.0 pwm=0 count=-8"
            " | Right: target=0.0 rpm=0.0 pwm=0 count=20")
        self.assertEqual((parsed.left_count, parsed.right_count), (-8, 20))
        self.assertFalse(parsed.armed)

    def test_invalid_geometry_and_feedback(self):
        with self.assertRaises(ValueError):
            EncoderOdometry(separation=0)
        for line in ("RX STATE 1 armed=0", "FAULT invalid command"):
            with self.assertRaises(ValueError):
                parse_feedback(line)
        with self.assertRaises(ValueError):
            parse_feedback("STATE 1 armed=0 | Left: target=nan rpm=0 pwm=0 count=0"
                           " | Right: target=0 rpm=0 pwm=0 count=0")


if __name__ == "__main__":
    unittest.main()
