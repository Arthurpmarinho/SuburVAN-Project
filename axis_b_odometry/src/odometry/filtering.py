"""Scan filtering before registration: voxel downsample, ROI crop, ground and moving-object removal."""

import numpy as np


def voxel_downsample(points: np.ndarray, voxel_size: float) -> np.ndarray:
    """Replace all points that fall in the same cubic voxel by their mean.

    Args:
        points: (N, 3) array of x, y, z coordinates in metres.
        voxel_size: edge length of each cube, in metres (0.2 in our pipeline).

    Returns:
        (M, 3) array with M <= N, one point per occupied voxel.
    """
    raise NotImplementedError("Your turn! See lesson 01.")
