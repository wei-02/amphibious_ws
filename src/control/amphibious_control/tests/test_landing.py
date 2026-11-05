import math
import unittest

from amphibious_control.flight_core import LandingSettler


class LandingTests(unittest.TestCase):
    def test_waits_for_continuous_low_speed(self):
        settle = LandingSettler(1.0)
        self.assertFalse(settle.ready(1.0, (0.0, 0.0, 0.0), 0.0, True))
        self.assertFalse(settle.ready(1.9, (0.0, 0.0, 0.0), 0.0, True))
        self.assertTrue(settle.ready(2.1, (0.0, 0.0, 0.0), 0.0, True))

    def test_movement_resets_dwell(self):
        settle = LandingSettler(1.0)
        settle.ready(1.0, (0.0, 0.0, 0.0), 0.0, True)
        self.assertFalse(settle.ready(1.9, (0.09, 0.0, 0.0), 0.0, True))
        self.assertFalse(settle.ready(2.1, (0.0, 0.0, 0.0), 0.0, True))
        self.assertTrue(settle.ready(3.2, (0.0, 0.0, 0.0), 0.0, True))

    def test_excessive_tilt_prevents_ready(self):
        settle = LandingSettler(1.0)
        self.assertFalse(settle.ready(2.0, (0.0, 0.0, 0.0), math.radians(9), True))

    def test_stale_or_nan_prevents_ready(self):
        for velocity, fresh in [((0, 0, 0), False), ((math.nan, 0, 0), True)]:
            settle = LandingSettler(1.0)
            self.assertFalse(settle.ready(2.0, velocity, 0.0, fresh))

    def test_does_not_delay_emergency_indefinitely(self):
        settle = LandingSettler(1.0)
        self.assertTrue(settle.ready(9.1, (0.2, 0.0, 0.0), 0.0, True))
        self.assertTrue(settle.timed_out)

    def test_clock_reset_restarts(self):
        settle = LandingSettler(10.0)
        self.assertFalse(settle.ready(1.0, (0.0, 0.0, 0.0), 0.0, True))
        self.assertFalse(settle.timed_out)

    def test_bad_limits_rejected(self):
        with self.assertRaises(ValueError):
            LandingSettler(0.0, duration=9, timeout=8)


if __name__ == '__main__':
    unittest.main()
