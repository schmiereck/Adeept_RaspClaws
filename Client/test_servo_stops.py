"""Servo end-stop normalization. No robot, no GUI, no Move import."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import protocol


class NormalizeTests(unittest.TestCase):
    def test_defaults_match_the_mechanical_limits(self):
        stops = protocol.default_servo_stops()
        self.assertEqual(len(stops), 14)
        self.assertEqual(stops[0], (100, 520))
        self.assertEqual(stops[11], (100, 520))
        self.assertEqual(stops[12], (100, 500))
        self.assertEqual(stops[13], (165, 270))
        self.assertEqual(protocol.servo_null(0), 300)
        self.assertEqual(protocol.servo_null(12), 300)
        self.assertEqual(protocol.servo_null(13), 200)

    def test_tilt_home_stays_inside_the_rebuilt_mount(self):
        self.assertEqual(protocol.normalize_servo_stop(200, 165, 270), (165, 270))

    def test_reversed_pair_is_swapped(self):
        self.assertEqual(protocol.normalize_servo_stop(300, 400, 200), (200, 400))

    def test_stop_widens_until_the_neutral_is_reachable(self):
        self.assertEqual(protocol.normalize_servo_stop(325, 400, 500), (325, 500))
        self.assertEqual(protocol.normalize_servo_stop(250, 165, 220), (165, 250))

    def test_driver_envelope_is_hard(self):
        self.assertEqual(protocol.normalize_servo_stop(300, 50, 600), (100, 520))

    def test_center_outside_the_envelope_does_not_pull_the_stop_past_it(self):
        self.assertEqual(protocol.normalize_servo_stop(50, 200, 400), (200, 400))
        self.assertEqual(protocol.normalize_servo_stop(900, 50, 60), (100, 101))

    def test_ends_stay_at_least_one_pulse_apart(self):
        self.assertEqual(protocol.normalize_servo_stop(200, 200, 200), (200, 201))
        self.assertEqual(protocol.normalize_servo_stop(100, 100, 100), (100, 101))
        self.assertEqual(protocol.normalize_servo_stop(520, 520, 520), (519, 520))

    def test_equal_ends_still_include_a_neutral_further_along(self):
        self.assertEqual(protocol.normalize_servo_stop(250, 200, 200), (200, 250))


if __name__ == '__main__':
    unittest.main()
