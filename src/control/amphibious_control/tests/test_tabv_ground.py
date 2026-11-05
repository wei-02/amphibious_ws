import math
import unittest

from amphibious_control.tabv_ground_core import validate_ground_path, follow_ground_path, ground_plan_usable


class GroundTrajectoryTests(unittest.TestCase):
    def test_ground_samples(self):
        self.assertEqual(validate_ground_path([[0, 0, 0], [.1, 0, 0]]), [(0, 0), (.1, 0)])

    def test_air_and_mixed_height_rejected(self):
        for points in ([[0, 0, 1], [.1, 0, 1]], [[0, 0, 0], [.1, 0, .1]]):
            with self.assertRaises(ValueError):
                validate_ground_path(points)

    def test_nan_and_discontinuity_rejected(self):
        for points in ([[0, 0, 0], [float('nan'), 0, 0]], [[0, 0, 0], [1, 0, 0]], []):
            with self.assertRaises(ValueError):
                validate_ground_path(points)

    def test_forward_tracking(self):
        linear, angular = follow_ground_path((0, 0), 0, [(0, 0), (.2, 0), (.4, 0)], lambda *args: True)
        self.assertGreater(linear, 0)
        self.assertEqual(angular, 0)

    def test_turn_before_translation(self):
        linear, angular = follow_ground_path((0, 0), math.pi / 2, [(0, 0), (.2, 0), (.4, 0)], lambda *args: True)
        self.assertEqual(linear, 0)
        self.assertLess(angular, 0)

    def test_blocked_segment_stops(self):
        self.assertEqual(follow_ground_path((0, 0), 0, [(0, 0), (.2, 0)], lambda *args: False), (0, 0))

    def test_large_cross_track_rejected(self):
        with self.assertRaises(ValueError):
            follow_ground_path((0, 1), 0, [(0, 0), (.2, 0)], lambda *args: True)

    def test_blocked_nearest_point_does_not_command_translation(self):
        self.assertEqual(follow_ground_path((-.1, 0), 0, [(0, 0), (.2, 0)], lambda *args: False), (0, 0))


class GroundPlanContinuityTests(unittest.TestCase):
    def test_bounded_replan_failure_can_reuse_validated_path(self):
        self.assertTrue(ground_plan_usable(dict(input_ready=True, trajectory_fresh=True, planner_state='NO_PATH'), 1.0))

    def test_expired_path_stops_even_if_planner_ready(self):
        for age in (2.01, -1.0, float('nan')):
            self.assertFalse(ground_plan_usable(dict(input_ready=True, trajectory_fresh=True, planner_state='PLAN_READY'), age))

    def test_input_support_and_authority_failures_are_not_softened(self):
        for state in ('WAIT_INPUT', 'WAIT_GROUND_SUPPORT', 'TARGET_GROUND_UNSUPPORTED', 'PLANNER_STALE'):
            self.assertFalse(ground_plan_usable(dict(input_ready=True, trajectory_fresh=True, planner_state=state), .5))
        self.assertFalse(ground_plan_usable(dict(input_ready=False, trajectory_fresh=True, planner_state='NO_PATH'), .5))
        self.assertFalse(ground_plan_usable(dict(input_ready=True, trajectory_fresh=False, planner_state='NO_PATH'), .5))
