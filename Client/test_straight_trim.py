"""Straight-walk trim. No robot and no GUI."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import protocol


class StraightTrimTests(unittest.TestCase):
    def test_positive_trim_lengthens_the_left_step_forward(self):
        self.assertEqual(protocol.apply_straight_trim(-35, -35, 4), (-39, -31))

    def test_positive_trim_lengthens_the_left_step_backward(self):
        self.assertEqual(protocol.apply_straight_trim(35, 35, 4), (39, 31))

    def test_zero_trim_and_turns_stay_put(self):
        self.assertEqual(protocol.apply_straight_trim(-35, -35, 0), (-35, -35))
        self.assertEqual(protocol.apply_straight_trim(35, -35, 4), (35, -35))
        self.assertEqual(protocol.apply_straight_trim(-20, -35, 4), (-20, -35))

    def test_trim_cannot_reverse_a_side(self):
        self.assertEqual(protocol.apply_straight_trim(-10, -10, 20), (-19, -1))
        self.assertEqual(protocol.apply_straight_trim(10, 10, -20), (1, 19))

    def test_negative_trim_shortens_the_left_step_forward(self):
        self.assertEqual(protocol.apply_straight_trim(-35, -35, -5), (-30, -40))


class CameraAngleTests(unittest.TestCase):
    def test_zero_degrees_is_the_calibrated_home(self):
        self.assertEqual(protocol.camera_angle_to_pulse(0, -67, 67, 200, 176, 270), 200)
        self.assertEqual(protocol.camera_angle_to_pulse(0, -100, 100, 315, 100, 500), 315)

    def test_ends_land_on_the_stops(self):
        self.assertEqual(protocol.camera_angle_to_pulse(67, -67, 67, 200, 176, 270), 270)
        self.assertEqual(protocol.camera_angle_to_pulse(-67, -67, 67, 200, 176, 270), 176)
        self.assertEqual(protocol.camera_angle_to_pulse(100, -100, 100, 300, 100, 500), 500)
        self.assertEqual(protocol.camera_angle_to_pulse(-100, -100, 100, 300, 100, 500), 100)

    def test_angles_outside_the_range_stay_on_the_stop(self):
        self.assertEqual(protocol.camera_angle_to_pulse(90, -67, 67, 200, 176, 270), 270)
        self.assertEqual(protocol.camera_angle_to_pulse(-90, -67, 67, 200, 176, 270), 176)

    def test_pulse_converts_back_to_the_same_angle(self):
        pulse = protocol.camera_angle_to_pulse(30, -67, 67, 200, 176, 270)
        angle = protocol.camera_pulse_to_angle(pulse, -67, 67, 200, 176, 270)
        # The servo only accepts whole pulses, so the angle comes back within one degree.
        self.assertLess(abs(angle - 30), 1.0)
        self.assertAlmostEqual(
            protocol.camera_pulse_to_angle(176, -67, 67, 200, 176, 270), -67, places=3)
        self.assertAlmostEqual(
            protocol.camera_pulse_to_angle(400, -67, 67, 200, 176, 270), 67, places=3)


if __name__ == '__main__':
    unittest.main()
