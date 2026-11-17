from dataclasses import dataclass

import numpy as np

from odometry.datatypes.imu_sample import ImuSample


@dataclass(frozen=True)
class Scan:
    timestamp_ns: int
    points: np.ndarray
    point_times_ns: np.ndarray
    imu_samples: list[ImuSample]

    def __post_init__(self) -> None:
        if isinstance(self.timestamp_ns, bool) or not isinstance(
            self.timestamp_ns, (int, np.integer)
        ):
            raise TypeError("timestamp_ns must be an integer")

        if (
            not isinstance(self.points, np.ndarray)
            or self.points.ndim != 2
            or self.points.shape[1] != 3
        ):
            raise ValueError("points must be a numpy array of shape (N, 3)")
        if not np.all(np.isfinite(self.points)):
            raise ValueError("points must contain only finite values")

        if (
            not isinstance(self.point_times_ns, np.ndarray)
            or self.point_times_ns.ndim != 1
            or len(self.point_times_ns) != len(self.points)
        ):
            raise ValueError("point_times_ns must be a 1D array with one value per point")
        if not np.issubdtype(self.point_times_ns.dtype, np.integer):
            raise ValueError("point_times_ns must have an integer dtype (nanoseconds)")

        if not isinstance(self.imu_samples, list):
            raise TypeError("imu_samples must be a list")
        for sample in self.imu_samples:
            if not isinstance(sample, ImuSample):
                raise TypeError("imu_samples must contain only ImuSample objects")

        self.points.flags.writeable = False
        self.point_times_ns.flags.writeable = False
