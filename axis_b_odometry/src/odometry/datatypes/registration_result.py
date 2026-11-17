from dataclasses import dataclass

import numpy as np

from odometry.datatypes.pose import Pose


def _is_count(value) -> bool:
    return (
        isinstance(value, (int, np.integer))
        and not isinstance(value, bool)
        and value >= 0
    )


@dataclass(frozen=True)
class RegistrationResult:
    """What the ICP returns: the pose it found and how good the alignment was."""

    pose: Pose
    fitness: float
    inliers: int
    residual: float
    iterations: int
    converged: bool

    def __post_init__(self) -> None:
        if not isinstance(self.pose, Pose):
            raise TypeError("pose must be a Pose")
        if not (0.0 <= self.fitness <= 1.0):
            raise ValueError("fitness must be in [0, 1]")
        if not _is_count(self.inliers):
            raise ValueError("inliers must be a non-negative integer")
        if not (np.isfinite(self.residual) and self.residual >= 0.0):
            raise ValueError("residual must be a finite number >= 0")
        if not _is_count(self.iterations):
            raise ValueError("iterations must be a non-negative integer")
        if not isinstance(self.converged, bool):
            raise TypeError("converged must be a bool")