import numpy as np

from odometry.datatypes.motion import Motion

class Pose:
    __slots__ = ("_matrix",)

    def __init__(self, matrix: np.ndarray) -> None:
        value = np.asarray(matrix, dtype=np.float64)
        if value.shape != (4, 4):
            raise ValueError("matrix must have shape (4, 4)")
        if not np.all(np.isfinite(value)):
            raise ValueError("matrix must contain only finite values")
        if not np.allclose(value[3], [0.0, 0.0, 0.0, 1.0]):
            raise ValueError("last row of matrix must be [0, 0, 0, 1]")
        self._matrix = value.copy()

    def as_matrix(self) -> np.ndarray:
        return self._matrix.copy()

    @classmethod
    def identity(cls) -> "Pose":
        return cls(np.eye(4, dtype=np.float64))

    @classmethod
    def from_matrix(cls, matrix: np.ndarray) -> "Pose":
        return cls(matrix)

    def translation(self) -> np.ndarray:
        return self._matrix[:3, 3].copy()

    def rotation(self) -> np.ndarray:
        return self._matrix[:3, :3].copy()

    def apply(self, points: np.ndarray) -> np.ndarray:
        value = np.asarray(points, dtype=np.float64)
        if value.ndim != 2 or value.shape[1] != 3:
            raise ValueError("points must have shape (N, 3)")
        rotation = self._matrix[:3, :3]
        translation = self._matrix[:3, 3]
        return value @ rotation.T + translation

    def compose(self, motion: Motion) -> "Pose":
        if not isinstance(motion, Motion):
            raise TypeError("motion must be an instance of Motion")
        return Pose(self._matrix @ motion.as_matrix())

    def motion_to(self, other: "Pose") -> Motion:
        """Motion that takes me (self) to `other`, seen from the vehicle at self.

        Solving  self @ M = other  for M gives  M = inverse(self) @ other.
        Same idea as subtraction: other - self = motion.
        """
        if not isinstance(other, Pose):
            raise TypeError("other must be an instance of Pose")

        # Take the rotation R and translation t of self (read only, no copy).
        rotation = self._matrix[:3, :3]
        translation = self._matrix[:3, 3]

        # Build inverse(self) with the rigid-body trick (no np.linalg.inv):
        #   R_inv = R.T       t_inv = -R.T @ t
        inv_self = np.eye(4)
        inv_self[:3, :3] = rotation.T
        inv_self[:3, 3] = -rotation.T @ translation

        # inverse(self) @ other: first the matrix of `other`, then undo `self`.
        return Motion(inv_self @ other._matrix)