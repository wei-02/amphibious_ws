import math
import unittest

from amphibious_tabv.ground_support import GroundSupport


def floor_points(height=0, omit=None):
    return [[column * .1 + .025, row * .1 + .025, height]
            for column in range(-20, 21) for row in range(-20, 21)
            if omit is None or not omit(column * .1 + .025, row * .1 + .025)]


class SupportTests(unittest.TestCase):
    def test_observed_flat_ground(self):
        support = GroundSupport(0)
        support.update(floor_points(), 1)
        self.assertTrue(support.traversable([0, 0, 0]))

    def test_missing_returns_remain_unknown(self):
        support = GroundSupport(0)
        support.update([], 1)
        self.assertEqual(set(support.data), {-1})
        self.assertFalse(support.traversable([0, 0, 0]))

    def test_no_returns_strip_not_filled(self):
        support = GroundSupport(0)
        support.update(floor_points(omit=lambda position_x, position_y: .4 < position_x < 1.4), 1)
        self.assertFalse(support.traversable([.9, 0, 0]))
        self.assertEqual(support.data[support.index([.9, 0, 0])], -1)

    def test_observed_trench_bottom_blocked(self):
        support = GroundSupport(0)
        support.update(floor_points(-.8), 1)
        self.assertEqual(support.data[support.index([0, 0, 0])], 100)
        self.assertFalse(support.traversable([0, 0, 0]))

    def test_footprint_stops_before_edge(self):
        support = GroundSupport(0)
        support.update(floor_points(omit=lambda position_x, position_y: position_x > .8), 1)
        self.assertFalse(support.traversable([.7, 0, 0]))
        self.assertTrue(support.traversable([0, 0, 0]))

    def test_steps_and_roughness_rejected(self):
        support = GroundSupport(0)
        support.update([[.025, .025, 0], [.125, .125, .1]], 1)
        self.assertEqual(support.data[support.index([0, 0, 0])], 100)

    def test_ceiling_not_ground_evidence(self):
        support = GroundSupport(0)
        support.update(floor_points(2), 1)
        self.assertEqual(set(support.data), {-1})

    def test_single_return_not_enough(self):
        support = GroundSupport(0)
        support.update([[.025, .025, 0]], 1)
        self.assertEqual(support.data[support.index([0, 0, 0])], -1)

    def test_expiry_and_clock_reset(self):
        support = GroundSupport(0, ttl=1)
        support.update(floor_points(), 2)
        support.update([], 4)
        self.assertFalse(support.traversable([0, 0, 0]))
        support.update(floor_points(), 5)
        support.update([], 1)
        self.assertEqual(set(support.data), {-1})

    def test_invalid_and_outside(self):
        support = GroundSupport(0)
        self.assertFalse(support.traversable([math.nan, 0, 0]))
        self.assertFalse(support.traversable([20, 0, 0]))
        with self.assertRaises(ValueError):
            GroundSupport(math.nan)


if __name__ == '__main__':
    unittest.main()
