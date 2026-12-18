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


if __name__ == '__main__':
    unittest.main()
