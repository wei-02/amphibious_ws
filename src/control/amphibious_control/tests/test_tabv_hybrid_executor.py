#!/usr/bin/env python3
import importlib.util
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from tabv_plan_manage.msg import Bspline

source = Path(__file__).resolve().parents[1] / 'scripts' / 'tabv_hybrid_executor.py'
spec = importlib.util.spec_from_file_location('hybrid_executor', source)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class HybridExecutorTests(unittest.TestCase):
    def controller(self):
        control = module.TabvHybridExecutor.__new__(module.TabvHybridExecutor)
        control.lock = threading.RLock()
        control.stop_ground = Mock()
        control.air_active = Mock()
        control.publish_air = Mock()
        control.start_action = Mock()
        control.set_state = Mock(side_effect=lambda state, reason: setattr(control, 'state', state))
        control.pending_action = None
        control.action_result = None
        control.fresh = lambda *args: True
        control.bool_value = lambda *args: True
        control.text = lambda name: 'AIRBORNE' if name == 'hybrid' else 'HOLD'
        control.points = [np.array(point, dtype=float) for point in
                          ([0, 0, 0], [1, 0, 0], [2, 0, 0], [2, 0, .5], [3, 0, .6], [4, 0, .4], [4, 0, 0], [5, 0, 0])]
        control.segments = [(0, 0, 2), (1, 3, 5), (0, 6, 7)]
        control.current_segment = control.current_index = 0
        control.inputs = {'odom': (np.array([2, 0, .5, 0]), time.monotonic())}
        control.takeoff_height = .5
        control.clear = lambda *args, **kwargs: True
        control.support = Mock()
        control.support.traversable.return_value = True
        return control

    @patch.object(rospy.Time, 'now', return_value=rospy.Time(10))
    def test_takeoff_ack_does_not_repeat_service(self, unused):
        control = self.controller()
        control.state = 'WAIT_AIR'
        control.action_result = (True, 'accepted')
        control.execute_takeoff()
        control.start_action.assert_not_called()
        self.assertEqual(control.state, 'AIR')
        self.assertEqual(control.current_segment, 1)

    def test_takeoff_wait_does_not_repeat_service(self):
        control = self.controller()
        control.state = 'WAIT_AIR'
        control.action_result = (True, 'accepted')
        control.text = lambda name: 'TAKING_OFF'
        control.execute_takeoff()
        control.execute_takeoff()
        control.start_action.assert_not_called()
        self.assertEqual(control.current_segment, 0)

    def test_landing_requires_confirmed_landed(self):
        control = self.controller()
        control.state = 'WAIT_LAND'
        control.current_segment = 1
        control.action_result = (True, 'accepted')
        control.execute_land()
        control.start_action.assert_not_called()
        self.assertEqual(control.current_segment, 1)
        control.text = lambda name: 'GROUND_IDLE' if name == 'hybrid' else 'LANDED'
        control.execute_land()
        self.assertEqual(control.state, 'GROUND')
        self.assertEqual(control.current_segment, 2)

    def test_service_rejection_latches_fault(self):
        control = self.controller()
        control.state = 'WAIT_AIR'
        control.action_result = (False, 'refused')
        control.execute_takeoff()
        self.assertEqual(control.state, 'FAULT')
        control.start_action.assert_not_called()

    def test_ground_intermediate_point_is_not_endpoint(self):
        control = self.controller()
        control.ground_lookahead = .1
        control.waypoint_tolerance = .22
        control.transition_tolerance = .12
        control.ground_command_for = Mock(return_value=(.1, 0.0, .05))
        control.publish_ground = Mock()
        reached = control.advance_ground(np.array([.95, 0, 0, 0]))
        self.assertFalse(reached)
        control.publish_ground.assert_called_once()

    def test_final_ground_segment_uses_goal_tolerance(self):
        control = self.controller()
        control.current_segment = 2
        control.current_index = 6
        control.ground_lookahead = .35
        control.waypoint_tolerance = .22
        control.transition_tolerance = .12
        control.ground_command_for = Mock(return_value=(.1, 0.0, .18))
        control.publish_ground = Mock()
        reached = control.advance_ground(np.array([4.82, 0, 0, 0]))
        self.assertTrue(reached)
        control.stop_ground.assert_called_once()

    @patch.object(rospy.Time, 'now', return_value=rospy.Time(10))
    def test_air_intermediate_point_does_not_land(self, unused):
        control = self.controller()
        control.state = 'AIR'
        control.current_segment = 1
        control.current_index = 3
        control.air_tolerance = .12
        control.air_command = control.points[3].copy()
        control.air_command_stamp = 9.95
        control.execute_air(np.array([2, 0, .5, 0]))
        self.assertEqual(control.current_index, 4)
        self.assertEqual(control.state, 'AIR')

    def test_replan_does_not_reset_active_mode(self):
        control = self.controller()
        control.state = 'AIR'
        control.plan_key = (1, 1.0)
        control.plan_callback(Bspline(traj_id=2))
        self.assertEqual(control.state, 'AIR')
        self.assertEqual(control.plan_key, (1, 1.0))

    def test_fault_does_not_accept_latched_path(self):
        control = self.controller()
        control.state = 'FAULT'
        control.plan_key = None
        control.plan_callback(Bspline(traj_id=3))
        self.assertEqual(control.state, 'FAULT')

    def test_corridor_can_exit_occupied_start_voxel(self):
        control = self.controller()
        control.obstacle_half_extent = .075
        control.obstacles = np.array([[0.0, 0.0, 0.0]])
        self.assertTrue(module.TabvHybridExecutor.clear(
            control, np.array([0.0, 0.0, 0.0]), np.array([0.0, 0.0, .3])))

    def test_corridor_rejects_occupied_voxel_after_start(self):
        control = self.controller()
        control.obstacle_half_extent = .075
        control.obstacles = np.array([[0.0, 0.0, .15]])
        self.assertFalse(module.TabvHybridExecutor.clear(
            control, np.array([0.0, 0.0, 0.0]), np.array([0.0, 0.0, .3])))

    def test_project_search_modes_preserves_mixed_mode_order(self):
        search_points = np.asarray([
            [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0],
            [2.0, 0.0, .5], [2.0, 0.0, .5], [3.0, 0.0, 0.0]])
        samples = np.asarray([
            [0.0, 0.0, 0.0], [.5, 0.0, 0.0], [1.0, 0.0, .1],
            [1.5, 0.0, .4], [2.0, 0.0, .4], [2.5, 0.0, .1], [3.0, 0.0, 0.0]])
        modes = module.project_search_modes(samples, search_points, [0, 0, 1, 1, 0, 0])
        collapsed = [mode for index, mode in enumerate(modes) if index == 0 or mode != modes[index - 1]]
        self.assertEqual(collapsed, [0, 1, 0])


if __name__ == '__main__':
    unittest.main()
