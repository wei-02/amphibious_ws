import math
import unittest

from amphibious_control.navigation_core import FlatGrid, GoalExplorer, SpatialProgress


class ExplorationTests(unittest.TestCase):
    def setUp(self):
        self.grid = FlatGrid(resolution=0.1, size=8, radius=0.15, floor_z=0)
        self.explorer = GoalExplorer(self.grid)

    def observe_patch(self, center, radius, now):
        points = [(center[0] + dx * 0.1 + 0.05, center[1] + dy * 0.1 + 0.05, 0)
                  for dx in range(-radius, radius) for dy in range(-radius, radius)]
        self.grid.observe(points, now)

    def test_far_unknown_goal_selects_safe_frontier_not_goal(self):
        self.observe_patch((0, 0), 12, 1)
        free = self.grid.navigable(1)
        path, mode, reason = self.explorer.choose((0, 0), (50, 0), free, 1)
        self.assertEqual(mode, 'EXPLORE')
        self.assertGreater(path[-1][0], 0.5)
        self.assertLess(path[-1][0], 1.2)
        self.assertTrue(all(self.grid.cell(point) in free for point in path))
        self.assertNotEqual(path[-1], (50, 0))

    def test_map_growth_advances_subgoal_then_reaches_final_goal(self):
        position = (0, 0)
        goal = (3, 0)
        endpoints = []
        for now in range(1, 8):
            self.observe_patch(position, 12, now)
            free = self.grid.navigable(now)
            path, mode, _ = self.explorer.choose(position, goal, free, now)
            self.assertTrue(path)
            endpoints.append(path[-1][0])
            if mode == 'GOAL':
                self.assertEqual(path[-1], goal)
                break
            self.assertEqual(mode, 'EXPLORE')
            self.explorer.mark_visited(path[-1], now)
            position = path[-1]
        self.assertEqual(mode, 'GOAL')
        self.assertGreater(endpoints[-1], endpoints[0])

    def test_frontier_visit_does_not_fake_goal_completion(self):
        self.observe_patch((0, 0), 12, 1)
        free = self.grid.navigable(1)
        path, _, _ = self.explorer.choose((0, 0), (50, 0), free, 1)
        self.explorer.mark_visited(path[-1], 1)
        following, mode, _ = self.explorer.choose(path[-1], (50, 0), free, 2)
        self.assertNotIn(mode, ('GOAL', 'APPROACH'))
        if following:
            self.assertGreaterEqual(math.dist(following[-1], path[-1]), 0.45)

    def test_no_ground_support_never_drives_into_unknown(self):
        path, mode, _ = self.explorer.choose((0, 0), (50, 0), set(), 1)
        self.assertEqual(path, [])
        self.assertEqual(mode, 'BLOCKED')

    def test_obstacle_goal_uses_reachable_safe_standoff(self):
        self.observe_patch((0, 0), 25, 1)
        self.grid.observe([(1, 0, 0.2)], 1)
        free = self.grid.navigable(1)
        path, mode, _ = self.explorer.choose((0, 0), (1, 0), free, 1)
        self.assertEqual(mode, 'APPROACH')
        self.assertNotEqual(path[-1], (1, 0))
        self.assertIn(self.grid.cell(path[-1]), free)
        self.assertGreater(math.dist(path[-1], (1, 0)), self.grid.radius)
        self.assertLess(math.dist(path[-1], (1, 0)), 0.5)

    def test_unknown_goal_is_not_reported_as_obstacle_approach(self):
        self.observe_patch((0, 0), 12, 1)
        _, mode, _ = self.explorer.choose((0, 0), (2, 0), self.grid.navigable(1), 1)
        self.assertEqual(mode, 'EXPLORE')

    def test_obstacle_expiration_does_not_authorize_approach(self):
        self.observe_patch((0, 0), 25, 32)
        self.grid.obstacles[self.grid.cell((1, 0))] = 1
        _, mode, _ = self.explorer.choose((0, 0), (1, 0), self.grid.navigable(32), 32)
        self.assertEqual(mode, 'GOAL')

    def test_recenter_preserves_world_coordinates_and_clips_old_cells(self):
        self.observe_patch((0, 0), 12, 1)
        self.grid.observe([(3.05, 0.05, 0.2)], 1)
        obstacle = self.grid.center(self.grid.cell((3.05, 0.05)))
        self.assertTrue(self.grid.recenter((3.0, 0)))
        self.assertIn(self.grid.cell(obstacle), self.grid.obstacles)
        self.assertAlmostEqual(self.grid.center(self.grid.cell(obstacle))[0], obstacle[0])
        self.assertTrue(all(self.grid.inside(cell) for cell in self.grid.support))
        self.assertFalse(self.grid.recenter((3.1, 0)))

    def test_rolling_map_supports_goal_beyond_initial_window(self):
        position, goal = (0, 0), (7, 0)
        for now in range(1, 20):
            self.grid.recenter(position)
            self.observe_patch(position, 12, now)
            path, mode, _ = self.explorer.choose(position, goal, self.grid.navigable(now), now)
            self.assertTrue(path)
            if mode == 'GOAL':
                break
            self.explorer.mark_visited(path[-1], now)
            position = path[-1]
        self.assertEqual(mode, 'GOAL')
        self.assertGreater(self.grid.origin[0], -4)

    def test_route_does_not_cross_unknown_gap(self):
        self.observe_patch((0, 0), 12, 1)
        self.observe_patch((3, 0), 8, 1)
        path, mode, _ = self.explorer.choose((0, 0), (3, 0), self.grid.navigable(1), 1)
        self.assertEqual(mode, 'EXPLORE')
        self.assertLess(path[-1][0], 1.2)


    def initial_frontier(self):
        self.observe_patch((0, 0), 12, 1)
        free = self.grid.navigable(1)
        path, mode, _ = self.explorer.choose((0, 0), (50, 0), free, 1)
        self.assertEqual(mode, 'EXPLORE')
        return path[-1], free

    def test_replanning_within_candidate_exclusion_keeps_current_subgoal(self):
        endpoint, free = self.initial_frontier()
        position = (endpoint[0] - 0.16, endpoint[1])
        self.assertLess(math.dist(position, endpoint), 0.25)
        path, mode, _ = self.explorer.choose(position, (50, 0), free, 2)
        self.assertEqual(mode, 'EXPLORE')
        self.assertEqual(path[-1], endpoint)

    def test_arrival_dwell_does_not_replace_subgoal(self):
        endpoint, free = self.initial_frontier()
        for now in (2, 2.8, 3.6):
            path, mode, _ = self.explorer.choose((endpoint[0] - 0.05, endpoint[1]), (50, 0), free, now)
            self.assertEqual(mode, 'EXPLORE')
            self.assertEqual(path[-1], endpoint)

    def test_new_map_frontiers_do_not_interrupt_safe_current_subgoal(self):
        endpoint, _ = self.initial_frontier()
        self.observe_patch((0, 0), 25, 2)
        path, mode, _ = self.explorer.choose((0.2, 0), (50, 0), self.grid.navigable(2), 2)
        self.assertEqual(mode, 'EXPLORE')
        self.assertEqual(path[-1], endpoint)

    def test_new_obstacle_invalidates_committed_subgoal(self):
        endpoint, _ = self.initial_frontier()
        self.grid.observe([(*endpoint, 0.2)], 2)
        free = self.grid.navigable(2)
        path, _, _ = self.explorer.choose((0, 0), (50, 0), free, 2)
        self.assertTrue(not path or path[-1] != endpoint)
        self.assertTrue(all(self.grid.cell(point) in free for point in path))
        if not path:
            self.assertIsNone(self.explorer.active_subgoal)
        else:
            self.assertEqual(self.explorer.active_subgoal, path[-1])

    def test_lost_support_blocks_even_with_committed_subgoal(self):
        self.initial_frontier()
        path, mode, _ = self.explorer.choose((0, 0), (50, 0), set(), 2)
        self.assertEqual(path, [])
        self.assertEqual(mode, 'BLOCKED')

    def test_reachable_final_goal_overrides_committed_frontier(self):
        self.observe_patch((0, 0), 12, 1)
        self.explorer.choose((0, 0), (3, 0), self.grid.navigable(1), 1)
        self.observe_patch((1.5, 0), 35, 2)
        path, mode, _ = self.explorer.choose((0, 0), (3, 0), self.grid.navigable(2), 2)
        self.assertEqual(mode, 'GOAL')
        self.assertEqual(path[-1], (3, 0))
        self.assertIsNone(self.explorer.active_subgoal)

    def test_new_goal_releases_previous_commitment(self):
        endpoint, free = self.initial_frontier()
        path, mode, _ = self.explorer.choose((0, 0), (-50, 0), free, 2)
        self.assertEqual(mode, 'EXPLORE')
        self.assertNotEqual(path[-1], endpoint)
        self.assertLess(path[-1][0], 0)

    def test_visited_frontier_releases_commitment(self):
        endpoint, free = self.initial_frontier()
        self.explorer.mark_visited(endpoint, 2)
        self.assertIsNone(self.explorer.active_subgoal)
        path, _, _ = self.explorer.choose(endpoint, (50, 0), free, 2)
        self.assertTrue(not path or math.dist(path[-1], endpoint) >= 0.45)


    def test_visited_frontier_does_not_expire_into_repeated_local_loop(self):
        endpoint, _ = self.initial_frontier()
        self.explorer.mark_visited(endpoint, 2)
        self.observe_patch((0, 0), 12, 100)
        path, _, _ = self.explorer.choose(endpoint, (50, 0), self.grid.navigable(100), 100)
        self.assertTrue(not path or math.dist(path[-1], endpoint) >= 0.45)
        self.assertTrue(self.explorer.visited)

    def test_explicit_new_request_clears_frontier_visit_memory(self):
        endpoint, free = self.initial_frontier()
        self.explorer.mark_visited(endpoint, 2)
        self.explorer.reset()
        self.explorer.choose((0, 0), (50, 0), free, 2)
        self.assertEqual(self.explorer.visited, [])


class SpatialProgressTests(unittest.TestCase):
    def test_returning_to_old_regions_does_not_reset_timeout(self):
        progress = SpatialProgress(timeout=5)
        progress.reset(0)
        for position, now in (((0, 0), 0), ((0.3, 0), 1), ((0.3, 0.3), 2), ((0, 0.3), 3), ((0, 0), 4)):
            progress.observe(position, now)
        with self.assertRaisesRegex(ValueError, 'local cycling'):
            progress.observe((0.3, 0.3), 9)

    def test_new_ground_counts_as_progress_even_on_detour(self):
        progress = SpatialProgress(timeout=5)
        for index in range(8):
            progress.observe((-0.3 * index, 0), index * 3)
        self.assertEqual(len(progress.visited), 8)

    def test_local_motion_and_turning_do_not_fake_progress(self):
        progress = SpatialProgress(timeout=5)
        progress.observe((0.05, 0.05), 0)
        progress.observe((0.2, 0.2), 4)
        with self.assertRaises(ValueError):
            progress.observe((0.05, 0.05), 6)

    def test_new_goal_resets_spatial_progress_history(self):
        progress = SpatialProgress(timeout=5)
        progress.observe((0, 0), 0)
        progress.reset(10)
        progress.observe((0, 0), 10)
        self.assertEqual(progress.last_progress, 10)

    def test_invalid_progress_limits_and_observations(self):
        for value in (0, -1, float('nan')):
            with self.assertRaises(ValueError):
                SpatialProgress(timeout=value)
        with self.assertRaises(ValueError):
            SpatialProgress().observe((float('nan'), 0), 1)
