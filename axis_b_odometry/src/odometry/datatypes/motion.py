import numpy as np


class Motion:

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
    def identity(cls) -> "Motion":
        return cls(np.eye(4, dtype=np.float64))

    @classmethod
    def from_matrix(cls, matrix: np.ndarray) -> "Motion":
        return cls(matrix)

    def compose(self, other: "Motion") -> "Motion":
        if not isinstance(other, Motion):
            raise TypeError("other must be an instance of Motion")
        return Motion(self._matrix @ other._matrix)

    def inverse(self) -> "Motion":
        """
        p' = R·p + t
        Rᵀ·(p' - t) = p
        p = Rᵀ·p' - Rᵀ·t
        So R_inv = Rᵀ and t_inv = -Rᵀ·t.
        """
        rotation = self._matrix[:3, :3]
        translation = self._matrix[:3, 3]
        inv_rotation = rotation.T
        inv_translation = -inv_rotation @ translation
        inv_matrix = np.eye(4)
        inv_matrix[:3, :3] = inv_rotation
        inv_matrix[:3, 3] = inv_translation
        return Motion(inv_matrix)

    def apply(self, points: np.ndarray) -> np.ndarray:
        value = np.asarray(points, dtype=np.float64)
        if value.ndim != 2 or value.shape[1] != 3:
            raise ValueError("points must have shape (N, 3)")
        rotation = self._matrix[:3, :3]
        translation = self._matrix[:3, 3]
        return value @ rotation.T + translation

    def distance(self) -> float:
        """Metres travelled"""
        translation = self._matrix[:3, 3]
        return float(np.linalg.norm(translation))

    def angle(self) -> float:
        """Rotation angle in radians"""
        rotation = self._matrix[:3, :3]
        cos_angle = (np.trace(rotation) - 1.0) / 2.0
        return float(np.arccos(np.clip(cos_angle, -1.0, 1.0)))