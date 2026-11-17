from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ImuSample:
    """One IMU measurement in the vehicle frame (rad/s and m/s^2)."""

    timestamp_ns: int
    angular_velocity: np.ndarray
    linear_acceleration: np.ndarray

    def __post_init__(self) -> None:
        if isinstance(self.timestamp_ns, bool) or not isinstance(
            self.timestamp_ns, (int, np.integer)
        ):
            raise TypeError("timestamp_ns must be an integer")
        for name in ("angular_velocity", "linear_acceleration"):
            value = getattr(self, name)
            if not isinstance(value, np.ndarray) or value.shape != (3,):
                raise ValueError(f"{name} must be a numpy array of shape (3,)")
            if not np.all(np.isfinite(value)):
                raise ValueError(f"{name} must contain only finite values")