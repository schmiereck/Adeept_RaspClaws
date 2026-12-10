"""Decisions of the gait-height search, without a robot or a GUI."""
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
