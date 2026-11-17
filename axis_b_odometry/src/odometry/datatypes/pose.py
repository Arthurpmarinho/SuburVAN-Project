import numpy as np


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