#!/usr/bin/env python3
import math
import unittest

import numpy as np

from amphibious_control.flight_core import Alignment, CubicTrajectory, rotation


class FlightCoreTests(unittest.TestCase):
    def setUp(self):
        self.points = [[index * 0.1, 0, 1] for index in range(8)]
        self.knots = np.arange(-3, 9, dtype=float) * 0.5
        self.trajectory = CubicTrajectory(self.points, self.knots)
        self.identity = Alignment(np.zeros(3), np.eye(3), np.zeros(3), np.eye(3), [0, 0, 0])

    def test_linear_position_and_derivatives(self):
        for elapsed in (0, 0.3, 0.5, 1.1, 2.4):
            position, velocity, acceleration = self.trajectory.sample(elapsed)
            np.testing.assert_allclose(position, [0.1 + 0.2 * elapsed, 0, 1], atol=1e-12)
            np.testing.assert_allclose(velocity, [0.2, 0, 0], atol=1e-12)
            np.testing.assert_allclose(acceleration, np.zeros(3), atol=1e-12)

    def test_hold_endpoint(self):
        position, velocity, acceleration = self.trajectory.sample(100)
        np.testing.assert_allclose(position, [0.6, 0, 1])
        np.testing.assert_allclose(velocity, np.zeros(3))
        np.testing.assert_allclose(acceleration, np.zeros(3))

    def test_yaw_alignment_and_mount(self):
        yaw_rotation = rotation([0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)])
        alignment = Alignment([0, 0, 0], np.eye(3), [5, -2, 0], yaw_rotation, [0, 0, 0.1])
        np.testing.assert_allclose(alignment.reference([2, 0, 1]), [5, 0, 1], atol=1e-12)
        np.testing.assert_allclose(alignment.vector([0.5, 0, 0]), [0, 0.5, 0], atol=1e-12)
        np.testing.assert_allclose(alignment.measured_base([2, 0, 1], np.eye(3)), [5, 0, 1], atol=1e-12)

    def test_rotating_mount_correction(self):
        orientation = rotation([0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)])
        alignment = Alignment([0.2, 0, 0], np.eye(3), [0, 0, 0], np.eye(3), [0.2, 0, 0])
        np.testing.assert_allclose(alignment.measured_base([1, 0.2, 0], orientation), [1, 0, 0], atol=1e-12)

    def test_bad_data_rejected(self):
        cases = [(self.points, self.knots[:-1], 3), (self.points, self.knots, 2),
                 ([[float('nan'), 0, 0]] * 8, self.knots, 3),
                 (self.points, np.zeros(12), 3)]
        for points, knots, degree in cases:
            with self.assertRaises(ValueError):
                CubicTrajectory(points, knots, degree)

    def test_limits_rejected(self):
        for radius, height, speed in ((0.2, 3, 0.8), (6, 0.5, 0.8), (6, 3, 0.1)):
            with self.assertRaises(ValueError):
                self.trajectory.validate(self.identity, np.zeros(3), radius, height, speed, 1)

    def test_gravity_disagreement_rejected(self):
        with self.assertRaises(ValueError):
            Alignment(np.zeros(3), np.eye(3), np.zeros(3), rotation([1, 0, 0, 0]), [0, 0, 0])

    def test_against_independent_basis_nonuniform(self):
        knots = np.cumsum(np.linspace(0.2, 0.8, 12)) - 1.0
        points = np.random.default_rng(1).normal(size=(8, 3))
        trajectory = CubicTrajectory(points, knots)
        def basis(index, degree, stamp):
            if degree == 0:
                return float(knots[index] <= stamp < knots[index + 1])
            return ((stamp - knots[index]) / (knots[index + degree] - knots[index]) * basis(index, degree - 1, stamp)
                    + (knots[index + degree + 1] - stamp) / (knots[index + degree + 1] - knots[index + 1])
                    * basis(index + 1, degree - 1, stamp))

        def differentiated_basis(index, degree, stamp, derivative):
            if derivative == 0:
                return basis(index, degree, stamp)
            return (degree / (knots[index + degree] - knots[index])
                    * differentiated_basis(index, degree - 1, stamp, derivative - 1)
                    - degree / (knots[index + degree + 1] - knots[index + 1])
                    * differentiated_basis(index + 1, degree - 1, stamp, derivative - 1))

        for elapsed in np.linspace(0, trajectory.duration - 0.001, 30):
            outputs = trajectory.sample(elapsed)
            stamp = trajectory.begin + elapsed
            expected = [sum(points[index] * differentiated_basis(index, 3, stamp, derivative)
                            for index in range(len(points))) for derivative in range(3)]
            for value, expected_value in zip(outputs, expected):
                np.testing.assert_allclose(value, expected_value, atol=1e-10)


if __name__ == '__main__':
    unittest.main(verbosity=2)
