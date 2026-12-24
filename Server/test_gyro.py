"""The gyro reader without a robot."""
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'Client'))
import gait_calib
import gyro


def feed(tracker, seconds, rate, start=0.0, wobble=0.0, noise=0.05, seed=0):
    """rate: true turning about z in deg/s; the sensor adds a zero point of 0.8."""
    rng = random.Random(seed)
    count = int(round(seconds * 50))
    for i in range(count):
        t = start + (i + 1) / 50
        sway = wobble * math.sin(2 * math.pi * 1.7 * t)
        tracker.add(t, sway + rng.gauss(0, noise), sway + rng.gauss(0, noise),
                    rate + 0.8 + sway + rng.gauss(0, noise))
    return start + count / 50


class TrackerTests(unittest.TestCase):
    def test_turn_after_standing(self):
        tracker = gyro.GyroTracker()
        now = feed(tracker, 5, 0.0)
        self.assertAlmostEqual(tracker.bias, 0.8, delta=0.05)
        before = tracker.yaw
        now = feed(tracker, 6, 30.0, now, wobble=15, seed=1)
        self.assertAlmostEqual(tracker.yaw - before, 180.0, delta=1.5)
        self.assertAlmostEqual(tracker.bias, 0.8, delta=0.05)       # a turn does not move the zero point

    def test_slow_steady_turn_is_not_taken_for_the_zero_point(self):
        tracker = gyro.GyroTracker()
        now = feed(tracker, 5, 0.0)
        feed(tracker, 5, 3.0, now, seed=1)
        self.assertAlmostEqual(tracker.bias, 0.8, delta=0.05)

    def test_wrong_first_zero_point_is_dropped_after_a_while(self):
        tracker = gyro.GyroTracker()
        now = feed(tracker, 2, 5.0)
        self.assertGreater(tracker.bias, 5)
        feed(tracker, 14, 0.0, now, seed=1)
        self.assertAlmostEqual(tracker.bias, 0.8, delta=0.1)

    def test_spread_and_age(self):
        tracker = gyro.GyroTracker()
        self.assertIsNone(tracker.read(0.0))
        now = feed(tracker, 2, 0.0, wobble=10)
        got = tracker.read(now)
        self.assertIn(got['stats'][0], (10, 11))
        self.assertIsNone(tracker.read(now + 1.5))

    def test_time_going_backwards_is_ignored(self):
        tracker = gyro.GyroTracker()
        tracker.add(1.0, 0, 0, 10)
        tracker.add(1.0, 0, 0, 500)
        tracker.add(0.5, 0, 0, 500)
        tracker.add(1.1, 0, 0, 10)
        self.assertAlmostEqual(tracker.yaw, 1.0)


class ReaderTests(unittest.TestCase):
    def test_radians_become_degrees(self):
        now = iter([1.0, 1.02, 1.03])
        reader = gyro.GyroReader(lambda: (0.1, -0.2, 1.0), clock=lambda: next(now))
        reader.step()
        reader.step()
        rate = reader.read()['rate']
        self.assertAlmostEqual(rate[2], 57.29578, places=4)
        self.assertAlmostEqual(rate[1], -11.459156, places=4)

    def test_line_for_new_and_old_clients(self):
        tracker = gyro.GyroTracker()
        now = feed(tracker, 2, 0.0, wobble=10)
        line = gyro.format_line(tracker.read(now), (0.1, 0.2, 9.81))
        parts = line.split(' ')                                      # as ROSServer and the GUI take it apart
        self.assertEqual(len(parts[0][2:].split(',')), 3)
        self.assertEqual(parts[1], 'A:0.10,0.20,9.81')
        self.assertEqual(line.count('|') + line.count('\n'), 0)
        self.assertLess(line.rfind('G:'), 1)                          # the GUI looks for the last "G:"
        spread = gait_calib.parse_spread(line)
        self.assertIn(spread[0], (10, 11))
        self.assertAlmostEqual(spread[3], tracker.read(now)['stats'][3], places=2)


if __name__ == '__main__':
    unittest.main()
