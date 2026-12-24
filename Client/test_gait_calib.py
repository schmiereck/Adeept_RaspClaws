"""Decisions of the gait-height search, without a robot or a GUI."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gait_calib as gc


def _rows(gx, gy, count=20):
    return [(index * 0.25, gx, gy) for index in range(count)]


class ScoreTests(unittest.TestCase):
    def test_too_few_samples(self):
        self.assertIsNone(gc.score_rows(_rows(1, 1, count=7)))

    def test_mean_is_removed(self):
        steady = _rows(4, -3)
        wobble = [(index * 0.25, 4 + (index % 2), -3) for index in range(20)]
        self.assertAlmostEqual(gc.score_rows(steady), 0.0)
        self.assertGreater(gc.score_rows(wobble), 0.2)


class SpreadTests(unittest.TestCase):
    """The robot sums up 50 values a second. The score must mean the same as before."""

    def setUp(self):
        rate = [(4 + 6 * math.sin(i * 0.7), -3 + 2 * math.cos(i * 1.1)) for i in range(500)]
        self.single = [(i / 50, x, y) for i, (x, y) in enumerate(rate)]
        self.rows = []
        for start in range(0, 500, 10):
            xs, ys = zip(*rate[start:start + 10])
            mean_x, mean_y = sum(xs) / 10, sum(ys) / 10
            var_x = sum((x - mean_x) ** 2 for x in xs) / 10
            var_y = sum((y - mean_y) ** 2 for y in ys) / 10
            self.rows.append((start / 50, xs[-1], ys[-1], (10, mean_x, mean_y, var_x, var_y)))

    def test_same_score_as_from_every_single_value(self):
        self.assertAlmostEqual(gc.score_rows(self.rows), gc.score_rows(self.single), places=9)

    def test_old_robot_or_mixed_rows_use_the_single_values(self):
        plain = [row[:3] for row in self.rows]
        self.assertEqual(gc.score_rows([row[:3] + (None,) for row in self.rows]), gc.score_rows(plain))
        self.assertEqual(gc.score_rows(self.rows[:-1] + [self.rows[-1][:3] + (None,)]), gc.score_rows(plain))

    def test_too_few_lines(self):
        self.assertIsNone(gc.score_rows(self.rows[:7]))

    def test_parse(self):
        line = 'G:1.00,2.00,3.00 A:0.00,0.00,9.81 Y:93.10,512.300,1; V:10,0.100,-0.200,8.500,9.100;'
        self.assertEqual(gc.parse_spread(line), (10, 0.1, -0.2, 8.5, 9.1))
        for cut in range(1, 30):
            self.assertIsNone(gc.parse_spread(line[:-cut]))
        self.assertIsNone(gc.parse_spread('G:1.00,2.00,3.00 A:0.00,0.00,9.81'))


class SearchTests(unittest.TestCase):
    def setUp(self):
        self.base = {1: 10, 3: 0, 5: 30, 7: 0, 9: 0, 11: 0}

    def test_pitch_plus_is_front_up_rear_down(self):
        moved = gc.shift(self.base, gc.FRONT, gc.REAR, 1)
        self.assertEqual(moved[gc.LF], 25)
        self.assertEqual(moved[gc.RF], 15)
        self.assertEqual(moved[gc.LR], 15)
        self.assertEqual(moved[gc.RR], -15)
        self.assertEqual(moved[gc.LM], 0)
        self.assertEqual(moved[gc.RM], 0)

    def test_height_is_clamped(self):
        high = {channel: 40 for channel in gc.HEIGHT_CHANNELS}
        moved = gc.shift(high, gc.FRONT, gc.REAR, 1)
        self.assertEqual(moved[gc.LF], 40)
        self.assertEqual(moved[gc.LR], 25)

    def test_keeps_a_clear_pitch_improvement_and_preserves_the_rest(self):
        seen = []

        def measure(name, heights):
            seen.append(name)
            if name == 'Nick +15':
                return 0.15
            if name == 'Prüfung':
                return 0.16
            if name == 'Ausgang noch einmal':
                return 0.19
            return 0.18

        outcome = gc.search(measure, self.base)
        self.assertTrue(outcome['saved'])
        self.assertEqual(outcome['heights'][gc.LF], 25)
        self.assertEqual(outcome['heights'][gc.LR], 15)
        self.assertEqual(outcome['heights'][gc.RR], -15)
        self.assertEqual(outcome['heights'][gc.RF], 15)
        original = [0, 10, 30, 0, 0, 30, 0, 0, -10, 0, 0, 0, 15, 0]
        merged = gc.merge_offsets(original, outcome['heights'])
        self.assertEqual(merged, [0, 25, 30, 0, 0, 15, 0, -15, -10, 0, 0, 15, 15, 0])
        self.assertIn('Prüfung', seen)

    def test_rejects_a_winner_that_does_not_repeat(self):
        def measure(name, heights):
            if name == 'Nick +15':
                return 0.10
            if name == 'Prüfung':
                return 0.20
            return 0.18

        outcome = gc.search(measure, self.base)
        self.assertFalse(outcome['saved'])
        self.assertEqual(outcome['heights'], self.base)

    def test_noise_inside_the_margin_does_not_change_heights(self):
        def measure(name, heights):
            return 0.17

        outcome = gc.search(measure, self.base)
        self.assertFalse(outcome['saved'])
        self.assertEqual(outcome['heights'], self.base)
        self.assertEqual([name for name, _score, _heights in outcome['trials']], [
            'Ausgang',
            'Dreibein +15',
            'Dreibein -15',
            'Nick +15',
            'Nick -15',
            'Roll +15',
            'Roll -15',
        ])

    def test_abort_leaves_the_search(self):
        def measure(name, heights):
            raise gc.CalibAborted()

        with self.assertRaises(gc.CalibAborted):
            gc.search(measure, self.base)


if __name__ == '__main__':
    unittest.main()
