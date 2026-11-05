import math


def rotate(vector, quaternion):
    if len(vector) != 3 or len(quaternion) != 4 or not all(math.isfinite(value) for value in (*vector, *quaternion)):
        raise ValueError('Invalid vector or quaternion')
    norm = math.sqrt(sum(value * value for value in quaternion))
    if norm < 1e-8:
        raise ValueError('Zero quaternion')
    qx, qy, qz, qw = [value / norm for value in quaternion]
    vx, vy, vz = vector
    tx, ty, tz = 2 * (qy * vz - qz * vy), 2 * (qz * vx - qx * vz), 2 * (qx * vy - qy * vx)
    return [vx + qw * tx + qy * tz - qz * ty,
            vy + qw * ty + qz * tx - qx * tz,
            vz + qw * tz + qx * ty - qy * tx]


def base_position(position, quaternion, offset, origin_z):
    lever = rotate(offset, quaternion)
    return [position[0] - lever[0], position[1] - lever[1], position[2] - lever[2] + origin_z]


def sample_bspline(points, knots, degree, count=150):
    if (not isinstance(count, int) or count < 2 or degree < 1 or len(points) <= degree or len(knots) != len(points) + degree + 1
            or any(len(point) != 3 for point in points)
            or not all(math.isfinite(value) for point in points for value in point)
            or not all(math.isfinite(value) for value in knots)
            or any(first > second for first, second in zip(knots, knots[1:]))
            or knots[len(points)] <= knots[degree]):
        raise ValueError('Invalid spline')
    result = []
    for step in range(count):
        stamp = knots[degree] + (knots[len(points)] - knots[degree]) * step / (count - 1)
        span = len(points) - 1
        for index in range(degree, len(points)):
            if knots[index] <= stamp < knots[index + 1]:
                span = index
                break
        work = [list(point) for point in points[span - degree:span + 1]]
        for level in range(1, degree + 1):
            for index in range(degree, level - 1, -1):
                start = knots[span - degree + index]
                end = knots[span + 1 + index - level]
                weight = (stamp - start) / (end - start) if end > start else 0.0
                work[index] = [(1 - weight) * first + weight * second
                               for first, second in zip(work[index - 1], work[index])]
        result.append(work[degree])
    return result


class VoxelCloud:
    def __init__(self, resolution=0.1, ttl=10.0, limit=40000):
        self.resolution, self.ttl, self.limit = resolution, ttl, limit
        self.cells = {}
        self.last_stamp = None

    def update(self, points, stamp):
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.cells.clear()
        self.last_stamp = stamp
        for point in points:
            if all(math.isfinite(value) for value in point):
                key = tuple(int(math.floor(value / self.resolution)) for value in point)
                self.cells[key] = (tuple(point), stamp)
        self.cells = {key: entry for key, entry in self.cells.items() if 0 <= stamp - entry[1] <= self.ttl}
        if len(self.cells) > self.limit:
            self.cells = dict(sorted(self.cells.items(), key=lambda item: item[1][1], reverse=True)[:self.limit])
        return [entry[0] for entry in self.cells.values()]


class GroundHeightReference:
    def __init__(self, maximum_bias=.15):
        if not math.isfinite(maximum_bias) or maximum_bias <= 0:
            raise ValueError('Invalid ground height bias limit')
        self.maximum_bias = maximum_bias
        self.correction = 0.0
        self.active = False

    def update(self, raw_height, parked_on_reference_floor):
        if not math.isfinite(raw_height):
            raise ValueError('Invalid ground height')
        self.active = False
        if parked_on_reference_floor:
            if abs(raw_height) > self.maximum_bias:
                raise ValueError('GROUND_HEIGHT_BIAS_EXCESSIVE')
            self.correction = -raw_height
            self.active = True
        return raw_height + self.correction


def ground_search_reference(points, modes):
    if not 2 <= len(points) <= 10000 or len(points) != len(modes) or any(mode != 0 for mode in modes):
        raise ValueError('Ground reference requires an entirely ground TABV search route')
    if any(len(point) != 3 or not all(math.isfinite(value) for value in point) or abs(point[2]) > .04 for point in points):
        raise ValueError('Invalid ground search point')
    result = [list(points[0])]
    for first, second in zip(points, points[1:]):
        distance = math.dist(first, second)
        if distance > .5:
            raise ValueError('Discontinuous ground search route')
        if distance < 1e-6:
            continue
        count = max(1, math.ceil(distance / .05))
        for index in range(1, count + 1):
            result.append([first[axis] + (second[axis] - first[axis]) * index / count for axis in range(3)])
    if len(result) < 2 or len(result) > 20000:
        raise ValueError('Degenerate or oversized ground search route')
    return result
