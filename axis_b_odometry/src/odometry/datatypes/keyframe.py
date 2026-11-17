from dataclasses import dataclass
from typing import Optional

import numpy as np

from odometry.datatypes.keyframe_status import KeyframeStatus
from odometry.datatypes.pose import Pose


@dataclass(frozen=True)
class Keyframe:

    id: int
    timestamp_ns: int
    pose: Pose
    cloud: np.ndarray
    status: KeyframeStatus
    fitness: Optional[float] = None

    def __post_init__(self) -> None:
        if (
            isinstance(self.id, bool)
            or not isinstance(self.id, (int, np.integer))
            or self.id < 0
        ):
            raise ValueError("id must be a non-negative integer")
        if isinstance(self.timestamp_ns, bool) or not isinstance(
            self.timestamp_ns, (int, np.integer)
        ):
            raise TypeError("timestamp_ns must be an integer")
        if not isinstance(self.pose, Pose):
            raise TypeError("pose must be a Pose")
        if (
            not isinstance(self.cloud, np.ndarray)
            or self.cloud.ndim != 2
            or self.cloud.shape[1] != 3
        ):
            raise ValueError("cloud must be a numpy array of shape (N, 3)")
        if not np.all(np.isfinite(self.cloud)):
            raise ValueError("cloud must contain only finite values")
        if not isinstance(self.status, KeyframeStatus):
            raise TypeError("status must be a KeyframeStatus")
        if self.fitness is not None and not (0.0 <= self.fitness <= 1.0):
            raise ValueError("fitness must be None or in [0, 1]")
        self.cloud.flags.writeable = False
