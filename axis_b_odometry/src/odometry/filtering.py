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

