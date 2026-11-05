import unittest

from amphibious_control.hybrid_trajectory import AIR, GROUND, analyze_hybrid_plan, stabilize_modes


class HybridTrajectoryTests(unittest.TestCase):
    def mixed_points(self):
        return [[0, 0, 0], [.2, 0, 0], [.4, 0, 0], [.6, 0, .2], [.8, 0, .6],
                [1.0, 0, .7], [1.2, 0, .2], [1.4, 0, 0], [1.6, 0, 0]]

    def test_valid_ground_air_ground_plan(self):
        result = analyze_hybrid_plan(self.mixed_points(), [0, 0, 0, 1, 1, 1, 1, 0, 0])
        self.assertEqual([run['mode'] for run in result['runs']], [GROUND, AIR, GROUND])
        self.assertEqual([item['to_mode'] for item in result['transitions']], [AIR, GROUND])
        self.assertEqual(result['air_samples'], 4)

    def test_short_mode_island_is_stabilized(self):
        points = [[index * .1, 0, 0] for index in range(7)]
        _, modes = stabilize_modes(points, [0, 0, 1, 0, 0, 0, 0], minimum_samples=2, minimum_distance=.2)
        self.assertEqual(modes, [0] * 7)

    def test_rejects_air_start_and_air_goal(self):
        points = self.mixed_points()
        with self.assertRaisesRegex(ValueError, 'start'):
            analyze_hybrid_plan(points, [1, 1, 1, 1, 1, 1, 1, 0, 0])
        with self.assertRaisesRegex(ValueError, 'end'):
            analyze_hybrid_plan(points, [0, 0, 0, 1, 1, 1, 1, 1, 1])

    def test_rejects_ground_height_and_low_air_run(self):
        points = self.mixed_points()
        high_ground = [list(point) for point in points]
        high_ground[1][2] = .4
        with self.assertRaisesRegex(ValueError, 'ground height'):
            analyze_hybrid_plan(high_ground, [0, 0, 0, 1, 1, 1, 1, 0, 0])
        low_air = [list(point) for point in points]
        for index in range(3, 7):
            low_air[index][2] = .2
        with self.assertRaisesRegex(ValueError, 'minimum flight'):
            analyze_hybrid_plan(low_air, [0, 0, 0, 1, 1, 1, 1, 0, 0])

    def test_rejects_invalid_shape_mode_and_nonfinite_point(self):
        for points, modes in (([[0, 0, 0]], []), ([[0, 0, 0]], [2]), ([[0, float('nan'), 0]], [0])):
            with self.assertRaises(ValueError):
                analyze_hybrid_plan(points, modes)


if __name__ == '__main__':
    unittest.main()
