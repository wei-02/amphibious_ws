import numpy as np


def xyz_array(message):
    fields = {field.name: field for field in message.fields}
    if not all(name in fields and fields[name].datatype == 7 and fields[name].count == 1 for name in ('x', 'y', 'z')):
        raise ValueError('Expected scalar FLOAT32 xyz cloud')
    dtype = np.dtype(dict(names=['x', 'y', 'z'], formats=[('>' if message.is_bigendian else '<') + 'f4'] * 3,
                          offsets=[fields[name].offset for name in ('x', 'y', 'z')], itemsize=message.point_step))
    cloud = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                       strides=(message.row_step, message.point_step))
    points = np.column_stack([cloud[name].reshape(-1) for name in ('x', 'y', 'z')])
    return points[np.isfinite(points).all(axis=1)].astype(np.float64)


def xyz_bytes(points):
    points = np.asarray(points, dtype='<f4').reshape(-1, 3)
    return len(points), points.tobytes()


class ArrayVoxelCloud:
    def __init__(self, resolution=.1, ttl=10.0, limit=40000):
        if not np.isfinite(resolution) or resolution <= 0 or not np.isfinite(ttl) or ttl <= 0 or limit < 1:
            raise ValueError('Invalid voxel parameters')
        self.resolution, self.ttl, self.limit = resolution, ttl, limit
        self.points = np.empty((0, 3), dtype=np.float64)
        self.stamps = np.empty(0, dtype=np.float64)
        self.last_stamp = None

    def update(self, points, stamp):
        if not np.isfinite(stamp):
            raise ValueError('Invalid cloud stamp')
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.points = np.empty((0, 3), dtype=np.float64)
            self.stamps = np.empty(0, dtype=np.float64)
        self.last_stamp = stamp
        incoming = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        incoming = incoming[np.isfinite(incoming).all(axis=1)]
        keep = (stamp - self.stamps >= 0) & (stamp - self.stamps <= self.ttl)
        combined = np.concatenate((self.points[keep], incoming))
        stamps = np.concatenate((self.stamps[keep], np.full(len(incoming), stamp)))
        if len(combined):
            cells = np.floor(combined / self.resolution).astype(np.int64)
            _, reverse_indices = np.unique(cells[::-1], axis=0, return_index=True)
            indices = len(combined) - 1 - reverse_indices
            if len(indices) > self.limit:
                indices = indices[np.argsort(-stamps[indices], kind='stable')[:self.limit]]
            self.points, self.stamps = combined[indices], stamps[indices]
        else:
            self.points, self.stamps = combined, stamps
        return self.points
