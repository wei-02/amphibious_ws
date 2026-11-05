import math

from amphibious_tabv.preview_core import VoxelCloud


class GroundSupport:
    def __init__(self, floor_z, resolution=.2, size=16.0, ttl=5.0,
                 height_tolerance=.06, drop_threshold=.12, roughness=.08, minimum_points=2):
        if not all(math.isfinite(value) and value > 0 for value in
                   (resolution, size, ttl, height_tolerance, drop_threshold, roughness)):
            raise ValueError('Invalid support parameters')
        if not math.isfinite(floor_z) or minimum_points < 1:
            raise ValueError('Invalid support floor or evidence threshold')
        self.floor_z, self.resolution = floor_z, resolution
        self.width = int(round(size / resolution))
        self.origin = -self.width * resolution / 2
        self.tolerance, self.drop = height_tolerance, drop_threshold
        self.roughness, self.minimum = roughness, minimum_points
        self.voxels = VoxelCloud(resolution=.04, ttl=ttl, limit=60000)
        self.data, self.elevation = [-1] * (self.width * self.width), []

    def reset(self):
        self.voxels.cells.clear()
        self.voxels.last_stamp = None
        self.data, self.elevation = [-1] * (self.width * self.width), []

    def index(self, point):
        column = math.floor((point[0] - self.origin) / self.resolution)
        row = math.floor((point[1] - self.origin) / self.resolution)
        if 0 <= column < self.width and 0 <= row < self.width:
            return row * self.width + column
        return None

    def update(self, points, stamp):
        grouped = {}
        for point in self.voxels.update(points, stamp):
            index = self.index(point)
            if index is not None and point[2] <= self.floor_z + .35:
                grouped.setdefault(index, []).append(point[2])
        self.data, self.elevation = [-1] * (self.width * self.width), []
        for index, heights in grouped.items():
            if len(heights) < self.minimum:
                continue
            ordered = sorted(heights)
            median = ordered[len(ordered) // 2]
            supported = (abs(median - self.floor_z) <= self.tolerance
                         and ordered[0] >= self.floor_z - self.drop
                         and ordered[-1] - ordered[0] <= self.roughness)
            self.data[index] = 0 if supported else 100
            self.elevation.append([self.origin + (index % self.width + .5) * self.resolution,
                                   self.origin + (index // self.width + .5) * self.resolution, median])
        return self.data

    def traversable(self, point, radius=.3):
        if not all(math.isfinite(value) for value in (*point, radius)) or radius < 0:
            return False
        first_column = math.floor((point[0] - radius - self.origin) / self.resolution)
        last_column = math.floor((point[0] + radius - self.origin) / self.resolution)
        first_row = math.floor((point[1] - radius - self.origin) / self.resolution)
        last_row = math.floor((point[1] + radius - self.origin) / self.resolution)
        if min(first_column, first_row) < 0 or max(last_column, last_row) >= self.width:
            return False
        for row in range(first_row, last_row + 1):
            for column in range(first_column, last_column + 1):
                center_x = self.origin + (column + .5) * self.resolution
                center_y = self.origin + (row + .5) * self.resolution
                distance_x = max(abs(center_x - point[0]) - self.resolution / 2, 0)
                distance_y = max(abs(center_y - point[1]) - self.resolution / 2, 0)
                if distance_x ** 2 + distance_y ** 2 <= radius ** 2 and self.data[row * self.width + column] != 0:
                    return False
        return True
