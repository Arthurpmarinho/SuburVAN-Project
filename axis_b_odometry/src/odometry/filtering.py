import numpy as np


def voxel_downsample(points: np.ndarray, voxel_size: float) -> np.ndarray:
    points = np.asarray(points, dtype=float)

    if voxel_size <= 0:
        raise ValueError(f"voxel_size must be positive, got {voxel_size}")

    if len(points) == 0:
        return np.empty((0, 3))

    voxel_indices = np.floor(points / voxel_size).astype(np.int32)

    unique_voxels, inverse_indices = np.unique(voxel_indices, axis=0, return_inverse=True)
    inverse_indices = inverse_indices.ravel()

    counts_voxels = np.bincount(inverse_indices)
    
    sums_voxels = np.empty((len(unique_voxels), 3))

    for i in range(3):
        sums_voxels[:, i] = np.bincount(inverse_indices, weights=points[:, i])

    mean_voxels = sums_voxels / counts_voxels[:, np.newaxis]

    return mean_voxels



def crop_range(points: np.ndarray, max_range: float, min_range: float = 0.0) -> np.ndarray:
    """Keep only the points whose distance to the sensor is between min_range and max_range.

    The sensor is the origin (0, 0, 0) of every scan, so the distance of a point is the
    length of its (x, y, z) vector.

    - max_range (80 m in our pipeline): far points are noisy, and a small angle error
      becomes a large position error far away.
    - min_range (a few metres): very close points usually hit the vehicle itself, which
      moves with the sensor and would tell ICP that "nothing moved".

    Args:
        points: (N, 3) array of x, y, z coordinates in metres.
        max_range: keep points at most this far from the sensor, in metres.
        min_range: drop points closer than this to the sensor, in metres.

    Returns:
        (M, 3) array with M <= N, the points inside the range, in their original order.
    """
    points = np.asarray(points, dtype=float)

    if max_range <= 0:
        raise ValueError(f"max_range must be positive, got {max_range}")
    if min_range < 0:
        raise ValueError(f"min_range cannot be negative, got {min_range}")
    if min_range >= max_range:
        raise ValueError(f"min_range ({min_range}) must be smaller than max_range ({max_range})")


    distances = np.sqrt(np.sum(points**2, axis=1))

    mask = (distances >= min_range) & (distances <= max_range)

    return points[mask]