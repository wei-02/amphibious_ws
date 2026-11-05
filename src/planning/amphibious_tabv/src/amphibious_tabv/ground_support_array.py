import numpy as np
from amphibious_tabv.cloud_array import ArrayVoxelCloud
from amphibious_tabv.ground_support import GroundSupport


class ArrayGroundSupport(GroundSupport):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.array_voxels = ArrayVoxelCloud(.04, self.voxels.ttl, self.voxels.limit)

    def reset(self):
        super().reset()
        self.array_voxels = ArrayVoxelCloud(.04, self.voxels.ttl, self.voxels.limit)

    def update(self, points, stamp):
        points = self.array_voxels.update(points, stamp)
        points = points[points[:, 2] <= self.floor_z + .35]
        coordinates = np.floor((points[:, :2] - self.origin) / self.resolution).astype(np.int64)
        valid = ((coordinates >= 0) & (coordinates < self.width)).all(axis=1)
        points, coordinates = points[valid], coordinates[valid]
        cells = coordinates[:, 1] * self.width + coordinates[:, 0]
        order = np.lexsort((points[:, 2], cells))
        cells, heights = cells[order], points[order, 2]
        unique, first, counts = np.unique(cells, return_index=True, return_counts=True)
        enough = counts >= self.minimum
        unique, first, counts = unique[enough], first[enough], counts[enough]
        median, low, high = heights[first + counts // 2], heights[first], heights[first + counts - 1]
        supported = ((np.abs(median - self.floor_z) <= self.tolerance)
                     & (low >= self.floor_z - self.drop) & (high - low <= self.roughness))
        data = np.full(self.width * self.width, -1, dtype=np.int8)
        data[unique] = np.where(supported, 0, 100)
        self.data = data.tolist()
        self.elevation = np.column_stack((self.origin + (unique % self.width + .5) * self.resolution,
                                          self.origin + (unique // self.width + .5) * self.resolution, median)).tolist()
        return self.data
