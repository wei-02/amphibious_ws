import copy
import unittest

from amphibious_control.tabv_mission_core import validate_tabv_mission, transition_complete


class FixedMissionTests(unittest.TestCase):
    def document(self):
        return dict(frame='tabv_map', takeoff_height=1.1, segments=[dict(type='ground', target=[3.2, 1.2]),
                    dict(type='takeoff'), dict(type='air', target=[5.2, 1.2, 1.1]), dict(type='land'),
                    dict(type='ground', target=[6.0, 1.2])])

    def test_valid_fixed_task(self):
        self.assertEqual(len(validate_tabv_mission(self.document(), 1.1)), 5)

    def test_rejects_frame_height_and_order_mismatch(self):
        for field, value in [('frame', 'camera_init'), ('takeoff_height', 1.2)]:
            document = self.document()
            document[field] = value
            with self.assertRaises(ValueError): validate_tabv_mission(document, 1.1)
        document = self.document()
        document['segments'][1]['type'] = 'land'
        with self.assertRaises(ValueError): validate_tabv_mission(document, 1.1)

    def test_rejects_nonfinite_outside_and_unmatched_flight_height(self):
        for target in ([7, 1, 1.1], [5, float('nan'), 1.1], [5, 1, 1.4]):
            document = self.document()
            document['segments'][2]['target'] = target
            with self.assertRaises(ValueError): validate_tabv_mission(document, 1.1)

    def test_takeoff_requires_confirmed_airborne_and_ready(self):
        self.assertFalse(transition_complete('takeoff', True, True, 'TAKING_OFF', 'TAKEOFF', flight_ready=True))
        self.assertFalse(transition_complete('takeoff', False, False, 'AIRBORNE', 'HOLD', flight_ready=False))
        self.assertTrue(transition_complete('takeoff', False, False, 'AIRBORNE', 'HOLD', flight_ready=True))

    def test_landing_requires_release_contact_and_stationarity(self):
        self.assertFalse(transition_complete('land', False, True, 'LANDING', 'LANDED'))
        self.assertFalse(transition_complete('land', True, False, 'GROUND_IDLE', 'LANDED'))
        self.assertFalse(transition_complete('land', True, True, 'GROUND_IDLE', 'HOLD'))
        self.assertTrue(transition_complete('land', True, True, 'GROUND_IDLE', 'LANDED'))

    def test_ground_requires_task_completion_and_mode(self):
        self.assertFalse(transition_complete('ground', True, True, 'GROUND_DRIVING', 'IDLE', ground_done=True))
        self.assertFalse(transition_complete('ground', True, True, 'GROUND_IDLE', 'IDLE', ground_done=False))
        self.assertTrue(transition_complete('ground', True, True, 'GROUND_IDLE', 'IDLE', ground_done=True))


class PreflightSettlingTests(unittest.TestCase):
    def test_stationary_window(self):
        from amphibious_control.tabv_mission_core import stationary_pose_window
        history = [(index * .05, [3.0, 1.2, .01]) for index in range(55)]
        self.assertTrue(stationary_pose_window(history, 2.7))
        self.assertFalse(stationary_pose_window(history[-15:], 2.7))
        self.assertFalse(stationary_pose_window(history, 3.1))
        history[20] = (1.0, [20.0, 1.2, .01])
        self.assertFalse(stationary_pose_window(history, 2.7))

    def test_stationary_rejects_nonfinite(self):
        from amphibious_control.tabv_mission_core import stationary_pose_window
        history = [(index * .05, [3.0, 1.2, .01]) for index in range(55)]
        history[20] = (1.0, [float('nan'), 1.2, .01])
        self.assertFalse(stationary_pose_window(history, 2.7))


class AirReplanRetryTests(unittest.TestCase):
    def test_only_fresh_validated_planning_can_resume_same_target(self):
        from amphibious_control.tabv_mission_core import air_replan_retry_available
        planner = dict(input_ready=True, trajectory_fresh=True, planner_state='PLAN_READY')
        flight = 'HOLD: TABV planning unavailable: state=NO_PATH'
        self.assertTrue(air_replan_retry_available(planner, flight, 2.0, 0))
        for field, value in [('input_ready', False), ('trajectory_fresh', False), ('planner_state', 'NO_PATH')]:
            self.assertFalse(air_replan_retry_available(dict(planner, **{field: value}), flight, 2.0, 0))
        self.assertFalse(air_replan_retry_available(planner, flight, 1.9, 0))
        self.assertFalse(air_replan_retry_available(planner, flight, 2.0, 3))
        self.assertFalse(air_replan_retry_available(planner, 'FAULT: stale localization', 2.0, 0))
        self.assertFalse(air_replan_retry_available(planner, 'HOLD: Explicit hold', 2.0, 0))


class SharedPreflightAlignmentTests(unittest.TestCase):
    def test_known_shared_frame_requires_position_and_attitude_agreement(self):
        from amphibious_control.tabv_mission_core import shared_sim_pose_close
        self.assertTrue(shared_sim_pose_close([3, 1, 0], [3.01, 1.01, .01], [0, 0, 0, 1], [0, 0, 0, -1]))
        self.assertFalse(shared_sim_pose_close([3, 1, 0], [2.7, 1, 0], [0, 0, 0, 1], [0, 0, 0, 1]))
        self.assertFalse(shared_sim_pose_close([3, 1, 0], [3, 1, 0], [0, 0, 0, 1], [0, 0, .1, .994987437]))
        self.assertFalse(shared_sim_pose_close([3, 1, 0], [3, 1, 0], [0, 0, 0, 1], [0, 0, 0, 0]))
