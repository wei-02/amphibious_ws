import importlib.util
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import Mock

from std_srvs.srv import TriggerRequest

path = Path(__file__).resolve().parents[1] / 'scripts/ego_flight.py'
specification = importlib.util.spec_from_file_location('hybrid_flight_under_test', path)
module = importlib.util.module_from_spec(specification)
specification.loader.exec_module(module)


class AuthorizationTests(unittest.TestCase):
    def setUp(self):
        self.flight = module.EgoFlight.__new__(module.EgoFlight)
        self.flight.lock = threading.RLock()
        self.flight.require_mode_authorization = True
        self.flight.mode_authorization = (False, time.monotonic())
        self.flight.stage = 'IDLE'

    def test_direct_takeoff_cannot_bypass_mode_manager(self):
        response = self.flight.takeoff(TriggerRequest())
        self.assertFalse(response.success)
        self.assertIn('authorization', response.message)

    def test_expired_authorization_rejected(self):
        self.flight.mode_authorization = (True, time.monotonic() - 1.0)
        self.assertFalse(self.flight.takeoff(TriggerRequest()).success)

    def test_fresh_authorization(self):
        self.flight.mode_authorization = (True, time.monotonic())
        self.assertTrue(self.flight.authorized())

    def test_legacy_standalone_mode_unchanged(self):
        self.flight.require_mode_authorization = False
        self.assertTrue(self.flight.authorized())

    def test_second_takeoff_rechecks_health_after_landing(self):
        self.flight.stage = 'LANDED'
        self.flight.mode_authorization = (True, time.monotonic())
        self.flight.check_publishers = lambda: None
        self.flight.health = lambda: 'TEST_HEALTH_GUARD_REACHED'
        self.flight.conflicts = []
        response = self.flight.takeoff(TriggerRequest())
        self.assertFalse(response.success)
        self.assertEqual(response.message, 'TEST_HEALTH_GUARD_REACHED')

    def test_mission_watchdog_requires_fresh_lease(self):
        self.flight.mode_authorization = (True, time.monotonic())
        self.flight.mission_watchdog = True
        self.flight.mission_authorization = (False, time.monotonic())
        self.assertFalse(self.flight.authorized())
        self.flight.mission_authorization = (True, time.monotonic())
        self.assertTrue(self.flight.authorized())
        self.flight.mission_authorization = (True, time.monotonic() - 1)
        self.assertFalse(self.flight.authorized())

    def test_fault_does_not_allow_automatic_rearm(self):
        self.flight.stage = 'FAULT'
        self.flight.mode_authorization = (True, time.monotonic())
        self.assertFalse(self.flight.takeoff(TriggerRequest()).success)


class TabvGoalHandoverTests(unittest.TestCase):
    def setUp(self):
        self.flight = module.EgoFlight.__new__(module.EgoFlight)
        self.flight.lock = threading.RLock()
        self.flight.accept_goals = True
        self.flight.stage = 'TRACKING'
        self.flight.health = lambda: None
        self.flight.conflicts = []
        self.flight.frame = 'tabv_sim_origin'
        self.flight.planner_source = 'tabv_air_sim'
        self.flight.goal_stamp = 10.0
        self.flight.trajectory = object()
        self.previous_trajectory = self.flight.trajectory
        self.flight.transition = Mock()
        local = module.PoseStamped()
        local.pose.position.x = 2.0
        self.flight.inputs = {'local': (local, time.monotonic())}
        self.goal = module.PoseStamped()
        self.goal.header.frame_id = self.flight.frame
        self.goal.header.stamp = module.rospy.Time(20)

    def test_new_tabv_goal_holds_current_position_and_discards_old_trajectory(self):
        self.flight.goal(self.goal)
        self.assertEqual(self.flight.goal_stamp, 20.0)
        self.assertIsNone(self.flight.trajectory)
        self.assertEqual(list(self.flight.reference), [2.0, 0.0, 0.0])
        self.assertEqual(self.flight.transition.call_args[0][0], 'HOLD')

    def test_wrong_frame_does_not_cancel_current_tracking(self):
        self.goal.header.frame_id = 'wrong_frame'
        self.flight.goal(self.goal)
        self.assertEqual(self.flight.goal_stamp, 10.0)
        self.assertIs(self.flight.trajectory, self.previous_trajectory)
        self.flight.transition.assert_not_called()

    def test_unhealthy_goal_does_not_replace_current_trajectory(self):
        self.flight.health = lambda: 'stale input'
        self.flight.goal(self.goal)
        self.assertEqual(self.flight.goal_stamp, 10.0)
        self.assertIs(self.flight.trajectory, self.previous_trajectory)
        self.flight.transition.assert_not_called()

    def test_legacy_ego_handover_unchanged(self):
        self.flight.planner_source = 'ego'
        self.flight.goal(self.goal)
        self.assertEqual(self.flight.goal_stamp, 20.0)
        self.assertIs(self.flight.trajectory, self.previous_trajectory)
        self.flight.transition.assert_not_called()


if __name__ == '__main__':
    unittest.main()
