import math
import unittest

from amphibious_control.ground_core import GroundGate, ModeMachine, StationarityWindow


def observation(**changes):
    values = dict(fresh=True, grounded=True, armed=False, stationary=True, flight='IDLE')
    values.update(changes)
    return values


class GroundGateTests(unittest.TestCase):
    def setUp(self):
        self.gate = GroundGate()
        self.gate.step(1.0, 1.0, True)

    def test_new_command_and_ramp(self):
        self.gate.receive(1.01, 1.01, 2.0, 2.0)
        linear, angular = self.gate.step(1.1, 1.1, True)
        self.assertAlmostEqual(linear, 0.05)
        self.assertAlmostEqual(angular, 0.1)

    def test_disabled_ignores_command(self):
        self.gate.receive(1.01, 1.01, 0.2, 0.2)
        self.assertEqual(self.gate.step(1.1, 1.1, False), (0.0, 0.0))

    def test_old_command_not_resumed_after_grant(self):
        self.gate.receive(1.01, 1.01, 0.2, 0.2)
        self.gate.step(1.1, 1.1, False)
        self.assertEqual(self.gate.step(1.2, 1.2, True), (0.0, 0.0))

    def test_wall_timeout_stops_without_ramp(self):
        self.gate.receive(1.01, 1.01, 0.2, 0.2)
        self.gate.step(1.1, 1.1, True)
        self.assertEqual(self.gate.step(1.4, 1.1, True), (0.0, 0.0))

    def test_stamp_timeout(self):
        self.gate.receive(1.01, 0.5, 0.2, 0.2)
        self.assertEqual(self.gate.step(1.1, 1.1, True), (0.0, 0.0))

    def test_future_stamp(self):
        self.gate.receive(1.01, 2.0, 0.2, 0.2)
        self.assertEqual(self.gate.step(1.1, 1.1, True), (0.0, 0.0))

    def test_clock_reset(self):
        self.gate.receive(1.01, 1.01, 0.2, 0.2)
        self.assertEqual(self.gate.step(1.1, 0.5, True), (0.0, 0.0))
        self.assertFalse(self.gate.enabled)

    def test_nonfinite_command(self):
        for value in (math.nan, math.inf, -math.inf):
            self.assertFalse(self.gate.receive(1.01, 1.01, value, 0.0))
            self.assertEqual(self.gate.step(1.1, 1.1, True), (0.0, 0.0))

    def test_invalid_limits(self):
        for value in (0, -1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                GroundGate(max_linear=value)


class ModeTests(unittest.TestCase):
    def setUp(self):
        self.mode = ModeMachine(stationary_duration=0.5)

    def ground(self):
        self.mode.tick(observation(), 1.0)
        self.mode.tick(observation(), 1.6)
        self.assertTrue(self.mode.ground_allowed)

    def test_no_startup_movement_without_feedback(self):
        self.mode.tick(observation(fresh=False), 10.0)
        self.assertFalse(self.mode.ground_allowed)
        self.assertFalse(self.mode.takeoff_allowed)

    def test_restart_airborne_never_grants_ground(self):
        self.mode.tick(observation(armed=True, grounded=False, flight='HOLD'), 1.0)
        self.mode.tick(observation(armed=True, grounded=False, flight='HOLD'), 10.0)
        self.assertFalse(self.mode.ground_allowed)

    def test_startup_dwell_must_be_continuous(self):
        self.mode.tick(observation(), 1.0)
        self.mode.tick(observation(grounded=False), 1.4)
        self.mode.tick(observation(), 1.6)
        self.assertFalse(self.mode.ground_allowed)
        self.mode.tick(observation(), 2.2)
        self.assertTrue(self.mode.ground_allowed)

    def test_takeoff_waits_for_stop(self):
        self.ground()
        self.assertTrue(self.mode.request_takeoff(2.0)[0])
        self.assertFalse(self.mode.ground_allowed)
        self.assertIsNone(self.mode.tick(observation(stationary=False), 2.5))
        self.assertIsNone(self.mode.tick(observation(), 3.0))
        self.assertEqual(self.mode.tick(observation(), 3.6), 'takeoff')
        self.assertTrue(self.mode.takeoff_allowed)
        self.assertFalse(self.mode.ground_allowed)

    def test_stopping_requires_full_simulation_history(self):
        self.ground()
        self.mode.request_takeoff(2.0)
        self.assertIsNone(self.mode.tick(observation(motion_time=10.0), 2.1))
        self.assertIsNone(self.mode.tick(observation(motion_time=10.5), 4.0))
        self.assertIsNone(self.mode.tick(observation(motion_time=11.5), 5.0))
        self.assertEqual(self.mode.tick(observation(motion_time=12.3), 6.0), 'takeoff')

    def test_stopping_simulation_clock_reset_restarts_dwell(self):
        self.ground()
        self.mode.request_takeoff(2.0)
        self.mode.tick(observation(motion_time=10.0), 2.1)
        self.mode.tick(observation(motion_time=9.0), 3.0)
        self.assertIsNone(self.mode.tick(observation(motion_time=10.5), 4.0))
        self.assertEqual(self.mode.tick(observation(motion_time=11.3), 5.0), 'takeoff')

    def test_stop_timeout_refuses_takeoff(self):
        self.ground()
        self.mode.request_takeoff(2.0)
        self.mode.tick(observation(stationary=False), 13.0)
        self.assertEqual(self.mode.state, 'FAULT')
        self.assertFalse(self.mode.takeoff_allowed)

    def test_released_executor_cannot_takeoff(self):
        self.ground()
        self.mode.request_takeoff(2.0)
        self.mode.tick(observation(flight='RELEASED'), 2.1)
        self.assertEqual(self.mode.state, 'FAULT')

    def test_feedback_loss_latches_fault(self):
        self.ground()
        self.mode.tick(observation(fresh=False), 2.0)
        self.mode.tick(observation(), 3.0)
        self.assertEqual(self.mode.state, 'FAULT')
        self.assertFalse(self.mode.ground_allowed)

    def test_reset_requires_confirmed_ground(self):
        self.mode.fault('test', 1.0)
        self.assertFalse(self.mode.reset_ground(observation(armed=True), 2.0)[0])
        self.assertFalse(self.mode.reset_ground(observation(stationary=False), 2.0)[0])
        self.assertFalse(self.mode.reset_ground(observation(flight='FAULT'), 2.0)[0])
        self.assertTrue(self.mode.reset_ground(observation(), 2.0)[0])
        self.assertFalse(self.mode.ground_allowed)

    def test_ground_only_rejects_takeoff(self):
        self.mode = ModeMachine(flight_available=False, stationary_duration=0.5)
        self.ground()
        self.assertFalse(self.mode.request_takeoff(2.0)[0])

    def test_two_complete_cycles(self):
        self.ground()
        for offset in (0.0, 10.0):
            self.assertTrue(self.mode.request_takeoff(2.0 + offset)[0])
            self.mode.tick(observation(flight='LANDED' if offset else 'IDLE'), 2.1 + offset)
            self.assertEqual(self.mode.tick(observation(flight='LANDED' if offset else 'IDLE'), 2.7 + offset), 'takeoff')
            self.mode.tick(observation(armed=True, grounded=False, flight='HOLD'), 3.0 + offset)
            self.assertEqual(self.mode.state, 'AIRBORNE')
            self.assertTrue(self.mode.request_land(4.0 + offset)[0])
            self.mode.tick(observation(armed=True, grounded=False, flight='LANDING'), 4.1 + offset)
            self.assertFalse(self.mode.ground_allowed)
            self.mode.tick(observation(flight='LANDED'), 5.0 + offset)
            self.mode.tick(observation(flight='LANDED'), 5.6 + offset)
            self.assertTrue(self.mode.ground_allowed)
            self.assertFalse(self.mode.takeoff_allowed)

    def test_landing_keeps_flight_authority_until_touchdown(self):
        self.mode.transition('AIRBORNE', 'test', 1.0)
        self.assertTrue(self.mode.request_land(2.0)[0])
        self.assertTrue(self.mode.takeoff_allowed)
        self.assertFalse(self.mode.ground_allowed)
        self.mode.tick(observation(armed=True, grounded=False, flight='LANDING'), 2.1)
        self.assertTrue(self.mode.takeoff_allowed)
        self.mode.tick(observation(flight='LANDED'), 3.0)
        self.mode.tick(observation(flight='LANDED'), 3.6)
        self.assertFalse(self.mode.takeoff_allowed)
        self.assertTrue(self.mode.ground_allowed)

    def test_unexpected_airborne_restart_faults(self):
        self.mode.transition('AIRBORNE', 'test', 1.0)
        self.mode.tick(observation(armed=True, grounded=False, flight='IDLE'), 2.0)
        self.assertEqual(self.mode.state, 'FAULT')

    def test_no_automatic_ground_after_airborne_fault(self):
        self.mode.transition('AIRBORNE', 'test', 1.0)
        self.mode.tick(observation(armed=True, grounded=False, flight='FAULT'), 2.0)
        self.mode.tick(observation(flight='LANDED'), 4.0)
        self.assertFalse(self.mode.ground_allowed)



class StationarityTests(unittest.TestCase):
    def test_requires_full_window(self):
        window = StationarityWindow()
        for index in range(5):
            window.update(index * 0.1, (0, 0, 0), (0, 0, 0))
        self.assertFalse(window.stationary())
        window.update(0.5, (0, 0, 0), (0, 0, 0))
        self.assertTrue(window.stationary())

    def test_contact_jitter_below_rms_limit(self):
        window = StationarityWindow()
        for index in range(21):
            angular = 0.14 if index % 5 == 0 else 0.02
            window.update(index * 0.05, (0.001, 0, 0.003), (angular, 0, 0))
        self.assertTrue(window.stationary())

    def test_sustained_translation_rejected(self):
        window = StationarityWindow()
        for index in range(21):
            window.update(index * 0.05, (0.031, 0, 0), (0, 0, 0))
        self.assertFalse(window.stationary())

    def test_sustained_rotation_rejected(self):
        window = StationarityWindow()
        for index in range(21):
            window.update(index * 0.05, (0, 0, 0), (0, 0, 0.11))
        self.assertFalse(window.stationary())

    def test_signed_jitter_cannot_cancel(self):
        window = StationarityWindow()
        for index in range(21):
            window.update(index * 0.05, (0.04 if index % 2 else -0.04, 0, 0), (0, 0, 0))
        self.assertFalse(window.stationary())

    def test_sudden_motion_immediately_blocks(self):
        window = StationarityWindow()
        for index in range(21):
            window.update(index * 0.05, (0, 0, 0), (0, 0, 0))
        window.update(1.01, (0.16, 0, 0), (0, 0, 0))
        self.assertFalse(window.stationary())

    def test_nan_clears_history(self):
        window = StationarityWindow()
        for index in range(21):
            window.update(index * 0.05, (0, 0, 0), (0, 0, 0))
        window.update(1.1, (math.nan, 0, 0), (0, 0, 0))
        self.assertFalse(window.stationary())

    def test_clock_reset_and_gap_clear_history(self):
        for next_stamp in (0.1, 2.0):
            window = StationarityWindow()
            for index in range(21):
                window.update(index * 0.05, (0, 0, 0), (0, 0, 0))
            window.update(next_stamp, (0, 0, 0), (0, 0, 0))
            self.assertFalse(window.stationary())


if __name__ == '__main__':
    unittest.main()
