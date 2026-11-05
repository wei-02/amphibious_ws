import math
import unittest

from amphibious_tabv.preview_core import base_position, rotate, sample_bspline, VoxelCloud, GroundHeightReference


class TransformTests(unittest.TestCase):
    def test_initial_sensor_height_becomes_ground_base(self):
        self.assertEqual(base_position([0, 0, 0], [0, 0, 0, 1], [0, 0, .1], .1), [0, 0, 0])

    def test_yaw_rotates_lever_arm(self):
        result = base_position([1, 2, 3], [0, 0, math.sqrt(.5), math.sqrt(.5)], [.2, 0, .1], .1)
        for actual, expected in zip(result, [1, 1.8, 3]):
            self.assertAlmostEqual(actual, expected)

    def test_rotation_normalizes_quaternion(self):
        self.assertEqual(rotate([1, 2, 3], [0, 0, 0, 2]), [1, 2, 3])

    def test_invalid_rotation(self):
        for quaternion in ([0, 0, 0, 0], [0, 0, 0, math.nan]):
            with self.assertRaises(ValueError):
                rotate([1, 2, 3], quaternion)


class GroundHeightTests(unittest.TestCase):
    def test_small_parked_bias_is_zeroed(self):
        reference = GroundHeightReference()
        self.assertEqual(reference.update(-.07, True), 0)
        self.assertAlmostEqual(reference.correction, .07)
        self.assertTrue(reference.active)

    def test_airborne_height_preserves_last_calibration(self):
        reference = GroundHeightReference()
        reference.update(-.07, True)
        self.assertAlmostEqual(reference.update(.93, False), 1)
        self.assertFalse(reference.active)

    def test_missing_feedback_does_not_calibrate(self):
        reference = GroundHeightReference()
        self.assertEqual(reference.update(-.07, False), -.07)
        self.assertEqual(reference.correction, 0)

    def test_large_bias_is_rejected_not_hidden(self):
        reference = GroundHeightReference()
        reference.update(-.07, True)
        with self.assertRaises(ValueError):
            reference.update(-.16, True)
        self.assertAlmostEqual(reference.correction, .07)

    def test_nonfinite_height_is_rejected(self):
        with self.assertRaises(ValueError):
            GroundHeightReference().update(math.nan, True)


class SplineTests(unittest.TestCase):
    def test_linear_endpoints(self):
        samples = sample_bspline([[0, 0, 0], [2, 0, 0]], [0, 0, 1, 1], 1, 3)
        self.assertEqual(samples, [[0, 0, 0], [1, 0, 0], [2, 0, 0]])

    def test_cubic_bezier_midpoint(self):
        samples = sample_bspline([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]],
                                 [0, 0, 0, 0, 1, 1, 1, 1], 3, 3)
        self.assertEqual(samples[1], [.75, .5, 0])
        self.assertEqual(samples[-1], [0, 1, 0])

    def test_invalid_knots_and_samples(self):
        for knots, count in (([0, 1, 0, 1], 3), ([0, 0, 1, 1], 1), ([0, 0, math.nan, 1], 3)):
            with self.assertRaises(ValueError):
                sample_bspline([[0, 0, 0], [1, 0, 0]], knots, 1, count)


class CloudTests(unittest.TestCase):
    def test_voxel_filter_and_nonfinite(self):
        cloud = VoxelCloud()
        self.assertEqual(cloud.update([[0, 0, 0], [.01, 0, 0], [math.nan, 0, 0]], 1), [(.01, 0, 0)])

    def test_expiration(self):
        cloud = VoxelCloud(ttl=1)
        cloud.update([[0, 0, 0]], 1)
        self.assertEqual(cloud.update([], 2.1), [])

    def test_clock_reset(self):
        cloud = VoxelCloud()
        cloud.update([[0, 0, 0]], 10)
        self.assertEqual(cloud.update([[1, 0, 0]], 1), [(1, 0, 0)])

    def test_bound(self):
        cloud = VoxelCloud(limit=2)
        self.assertEqual(len(cloud.update([[0, 0, 0], [1, 0, 0], [2, 0, 0]], 1)), 2)


if __name__ == '__main__':
    unittest.main()


class GroundSearchReferenceTests(unittest.TestCase):
    def test_search_reference_preserves_route_and_densifies_without_shortcut(self):
        from amphibious_tabv.preview_core import ground_search_reference
        route = ground_search_reference([[0, 0, 0], [.2, 0, 0], [.2, .2, 0]], [0, 0, 0])
        self.assertEqual(route[0], [0, 0, 0])
        self.assertEqual(route[-1], [.2, .2, 0])
        self.assertIn([.2, 0, 0], route)
        self.assertTrue(all(math.dist(first, second) <= .050001 for first, second in zip(route, route[1:])))

    def test_air_nonfinite_discontinuous_and_degenerate_search_rejected(self):
        from amphibious_tabv.preview_core import ground_search_reference
        for points, modes in [([[0, 0, 0], [.1, 0, 0]], [0, 1]),
                              ([[0, 0, 0], [.1, 0, 1]], [0, 0]),
                              ([[0, 0, 0], [float('nan'), 0, 0]], [0, 0]),
                              ([[0, 0, 0], [1, 0, 0]], [0, 0]),
                              ([[0, 0, 0], [0, 0, 0]], [0, 0])]:
            with self.assertRaises(ValueError):
                ground_search_reference(points, modes)
