import math

import numpy as np


def rotation(quaternion):
    values = np.asarray(quaternion, dtype=float)
    if values.shape != (4,) or not np.isfinite(values).all():
        raise ValueError('Invalid quaternion')
    norm = np.linalg.norm(values)
    if not 0.9 < norm < 1.1:
        raise ValueError('Quaternion is not normalized')
    quaternion_x, quaternion_y, quaternion_z, quaternion_w = values / norm
    return np.array([
        [1 - 2 * (quaternion_y ** 2 + quaternion_z ** 2),
         2 * (quaternion_x * quaternion_y - quaternion_z * quaternion_w),
         2 * (quaternion_x * quaternion_z + quaternion_y * quaternion_w)],
        [2 * (quaternion_x * quaternion_y + quaternion_z * quaternion_w),
         1 - 2 * (quaternion_x ** 2 + quaternion_z ** 2),
         2 * (quaternion_y * quaternion_z - quaternion_x * quaternion_w)],
        [2 * (quaternion_x * quaternion_z - quaternion_y * quaternion_w),
         2 * (quaternion_y * quaternion_z + quaternion_x * quaternion_w),
         1 - 2 * (quaternion_x ** 2 + quaternion_y ** 2)],
    ])


class Alignment:
    def __init__(self, lidar_position, lidar_rotation, local_position, local_rotation, mount):
        self.mount = np.asarray(mount, dtype=float)
        self.initial_rotation = lidar_rotation
        self.rotation = local_rotation @ lidar_rotation.T
        if math.acos(np.clip(self.rotation[2, 2], -1.0, 1.0)) > math.radians(10):
            raise ValueError('LIO and PX4 gravity directions disagree by over 10 degrees')
        base_position = np.asarray(lidar_position) - lidar_rotation @ self.mount
        self.translation = np.asarray(local_position) - self.rotation @ base_position

    @classmethod
    def shared_simulation(cls, lidar_rotation, mount):
        mount = np.asarray(mount, dtype=float)
        return cls(lidar_rotation @ mount, lidar_rotation, [0.0, 0.0, mount[2]], lidar_rotation, mount)

    def shared_reference(self, position, lidar_position, lidar_rotation, local_position, maximum_disagreement):
        measured = self.measured_base(lidar_position, lidar_rotation)
        correction = np.asarray(local_position, dtype=float) - measured
        if not np.isfinite(correction).all() or np.linalg.norm(correction) > maximum_disagreement:
            raise ValueError('Shared simulation/PX4 disagreement exceeds limit')
        return self.reference(position) + correction

    def reference(self, position):
        return self.rotation @ (np.asarray(position) - self.initial_rotation @ self.mount) + self.translation

    def measured_base(self, position, orientation):
        return self.rotation @ (np.asarray(position) - orientation @ self.mount) + self.translation

    def vector(self, velocity):
        return self.rotation @ np.asarray(velocity)


class CubicTrajectory:
    def __init__(self, points, knots, degree=3):
        self.points = np.asarray(points, dtype=float)
        self.knots = np.asarray(knots, dtype=float)
        self.degree = degree
        if degree != 3 or self.points.ndim != 2 or self.points.shape[1] != 3 or len(self.points) < 4:
            raise ValueError('Expected a cubic 3D B-spline with at least four control points')
        if len(self.knots) != len(self.points) + degree + 1:
            raise ValueError('Invalid knot count')
        if not np.isfinite(self.points).all() or not np.isfinite(self.knots).all():
            raise ValueError('Non-finite B-spline data')
        if np.any(np.diff(self.knots) <= 0):
            raise ValueError('This executor requires strictly increasing EGO knots')
        self.begin = self.knots[degree]
        self.duration = self.knots[-degree - 1] - self.begin
        if not 0.05 < self.duration < 120:
            raise ValueError('Invalid trajectory duration')
        self.velocity_points, self.velocity_knots = self.derivative(self.points, self.knots, degree)
        self.acceleration_points, self.acceleration_knots = self.derivative(
            self.velocity_points, self.velocity_knots, degree - 1)

    @staticmethod
    def derivative(points, knots, degree):
        denominator = knots[degree + 1:degree + len(points)] - knots[1:len(points)]
        return degree * np.diff(points, axis=0) / denominator[:, None], knots[1:-1]

    @staticmethod
    def evaluate(points, knots, degree, stamp):
        span = min(len(points) - 1, max(degree, int(np.searchsorted(knots, stamp, side='right') - 1)))
        values = points[span - degree:span + 1].copy()
        for recursion in range(1, degree + 1):
            for index in range(degree, recursion - 1, -1):
                left = span - degree + index
                weight = (stamp - knots[left]) / (knots[left + degree - recursion + 1] - knots[left])
                values[index] = (1 - weight) * values[index - 1] + weight * values[index]
        return values[degree]

    def sample(self, elapsed):
        stamp = self.begin + np.clip(elapsed, 0.0, self.duration)
        position = self.evaluate(self.points, self.knots, 3, stamp)
        velocity = self.evaluate(self.velocity_points, self.velocity_knots, 2, stamp)
        acceleration = self.evaluate(self.acceleration_points, self.acceleration_knots, 1, stamp)
        if elapsed >= self.duration:
            velocity = np.zeros(3)
            acceleration = np.zeros(3)
        return position, velocity, acceleration

    def validate(self, transform, origin, max_radius, max_height, max_speed, max_acceleration):
        if np.max(np.linalg.norm(self.velocity_points, axis=1)) > max_speed:
            raise ValueError('Trajectory exceeds velocity limit')
        if np.max(np.linalg.norm(self.acceleration_points, axis=1)) > max_acceleration:
            raise ValueError('Trajectory exceeds acceleration limit')
        for point in self.points:
            local = transform.reference(point) - origin
            if np.linalg.norm(local[:2]) > max_radius or not -0.2 <= local[2] <= max_height:
                raise ValueError('Trajectory control hull exceeds flight envelope')


class LandingSettler:
    def __init__(self, started, duration=1.0, timeout=8.0):
        if not all(math.isfinite(value) for value in (started, duration, timeout)) or not 0 < duration < timeout:
            raise ValueError('Invalid landing settle interval')
        self.started, self.duration, self.timeout = started, duration, timeout
        self.stationary_since = None
        self.timed_out = False

    def ready(self, now, velocity, tilt, fresh):
        if now < self.started:
            self.started = now
            self.stationary_since = None
        self.timed_out = now - self.started >= self.timeout
        if self.timed_out:
            return True
        values = np.asarray(velocity, dtype=float)
        stationary = (fresh and values.shape == (3,) and np.isfinite(values).all() and math.isfinite(tilt)
                      and np.linalg.norm(values[:2]) < 0.08 and abs(values[2]) < 0.08
                      and abs(tilt) < math.radians(8))
        if not stationary:
            self.stationary_since = None
            return False
        if self.stationary_since is None:
            self.stationary_since = now
        return now - self.stationary_since >= self.duration


def tabv_air_points(points, knots, degree, modes, minimum_height, translation, matrix, alignment):
    if not modes or any(mode != 1 for mode in modes):
        raise ValueError('Ground or hybrid trajectory is not authorized for flight-only execution')
    raw = CubicTrajectory(points, knots, degree)
    if any(raw.sample(elapsed)[0][2] < minimum_height for elapsed in np.linspace(0, raw.duration, 200)):
        raise ValueError('TABV trajectory descends below airborne safety height')
    translation, matrix = np.asarray(translation), np.asarray(matrix)
    if (translation.shape != (3,) or matrix.shape != (3, 3)
            or not np.isfinite(translation).all() or not np.isfinite(matrix).all()):
        raise ValueError('Invalid TABV frame transform')
    return raw.points @ matrix.T + translation + alignment.initial_rotation @ alignment.mount
