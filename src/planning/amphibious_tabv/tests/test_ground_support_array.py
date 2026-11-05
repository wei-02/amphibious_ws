import unittest
import numpy as np
from amphibious_tabv.cloud_array import ArrayVoxelCloud
from amphibious_tabv.ground_support import GroundSupport
from amphibious_tabv.ground_support_array import ArrayGroundSupport
from amphibious_tabv.preview_core import VoxelCloud


class ArraySupportTests(unittest.TestCase):
    def test_matches_scalar_support_and_obstacles_over_updates(self):
        scalar, array = GroundSupport(0), ArrayGroundSupport(0)
        random = np.random.RandomState(42)
        for stamp in (1.0, 2.0, 8.0, .5):
            points = random.uniform(-2, 2, (2500, 3))
            points[:, 2] = np.where(points[:, 0] > .4, -.8, random.uniform(-.02, .02, len(points)))
            self.assertEqual(scalar.update(points.tolist(), stamp), array.update(points, stamp))
        self.assertEqual(array.update([], 20), [-1] * 6400)

    def test_voxel_matches_last_return_and_expiration(self):
        scalar, array = VoxelCloud(), ArrayVoxelCloud()
        for points, stamp in [([[0, 0, 0], [.01, 0, 0], [1, 0, 0]], 1), ([[1.01, 0, 0]], 2), ([], 12), ([[3, 0, 0]], .5)]:
            expected = scalar.update(points, stamp)
            actual = array.update(points, stamp)
            self.assertEqual(set(map(tuple, expected)), set(map(tuple, actual)))

    def test_limit_and_nonfinite_filter(self):
        cloud = ArrayVoxelCloud(limit=2)
        points = cloud.update([[0, 0, 0], [1, 0, 0], [float('nan'), 0, 0]], 1)
        self.assertEqual(len(points), 2)
        points = cloud.update([[2, 0, 0]], 2)
        self.assertEqual(len(points), 2)
        self.assertIn((2., 0., 0.), set(map(tuple, points)))


    def test_reset_discards_previous_evidence(self):
        support = ArrayGroundSupport(0)
        support.update([[.01, .01, 0], [.09, .09, 0]], 1)
        self.assertIn(0, support.data)
        support.reset()
        self.assertEqual(support.update([], 2), [-1] * 6400)
