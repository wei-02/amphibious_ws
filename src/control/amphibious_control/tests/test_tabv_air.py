import unittest

import numpy as np

from amphibious_control.flight_core import Alignment, tabv_air_points


class TabvAirTests(unittest.TestCase):
    def setUp(self):
        self.points = [[0, 0, 1], [.1, 0, 1], [.2, 0, 1], [.3, 0, 1]]
        self.knots = list(range(-3, 5))
        self.alignment = Alignment([0, 0, 0], np.eye(3), [0, 0, .165], np.eye(3), [0, 0, .1])

    def convert(self, modes=(1, 1), translation=(0, 0, -.15)):
        return tabv_air_points(self.points, self.knots, 3, modes, .55,
                               translation, np.eye(3), self.alignment)

    def test_base_to_sensor_equivalent_conversion(self):
        result = self.convert()
        np.testing.assert_allclose(result[:, 2], .95)
        np.testing.assert_allclose(self.alignment.reference(result[0]), [0, 0, 1.115])

    def test_ground_mode_rejected(self):
        with self.assertRaises(ValueError):
            self.convert((0, 0))

    def test_mixed_mode_rejected(self):
        with self.assertRaises(ValueError):
            self.convert((0, 1))

    def test_empty_modes_rejected(self):
        with self.assertRaises(ValueError):
            self.convert(())

    def test_low_trajectory_rejected(self):
        self.points = [[point[0], 0, .1] for point in self.points]
        with self.assertRaises(ValueError):
            self.convert()

    def test_invalid_transform_rejected(self):
        with self.assertRaises(ValueError):
            self.convert(translation=(0, 0, float('nan')))


class SharedSimulationTrackingTests(unittest.TestCase):
    def test_known_frame_does_not_freeze_transient_ekf_offset(self):
        alignment = Alignment.shared_simulation(np.eye(3), [0, 0, .1])
        np.testing.assert_allclose(alignment.measured_base([3, 1, 1.4], np.eye(3)), [3, 1, 1.4])
        np.testing.assert_allclose(alignment.shared_reference([3.2, 1, 1.4], [3, 1, 1.4], np.eye(3), [3.08, 1, 1.4], .6), [3.28, 1, 1.4])
        np.testing.assert_allclose(alignment.shared_reference([3.2, 1, 1.4], [3, 1, 1.4], np.eye(3), [2.92, 1, 1.4], .6), [3.12, 1, 1.4])

    def test_disagreement_is_checked_before_feedback_correction(self):
        alignment = Alignment.shared_simulation(np.eye(3), [0, 0, .1])
        for local in ([4, 1, 1.4], [float('nan'), 1, 1.4]):
            with self.assertRaises(ValueError):
                alignment.shared_reference([3.2, 1, 1.4], [3, 1, 1.4], np.eye(3), local, .6)

    def test_shared_frame_keeps_world_axes_after_ground_turn(self):
        rotation = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        alignment = Alignment.shared_simulation(rotation, [.1, 0, .1])
        np.testing.assert_allclose(alignment.rotation, np.eye(3), atol=1e-12)
        np.testing.assert_allclose(alignment.shared_reference([3, 1.1, 1.4], [3, 1.1, 1.4], rotation, [3.02, 1.0, 1.4], .6), [3.02, 1.0, 1.4])
