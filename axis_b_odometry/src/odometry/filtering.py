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

def segment_ground(
    points: np.ndarray,
    distance_threshold: float = 0.2,
    max_iterations: int = 100,
    max_tilt_deg: float = 20.0,
    seed: int | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Find the ground plane with RANSAC and mark which points belong to it.

    RANSAC loop, repeated max_iterations times:
        1. pick 3 random points and compute the plane through them;
        2. skip the plane if it is tilted more than max_tilt_deg from horizontal
           (a wall is a big plane too, but it is not the ground);
        3. count the points closer than distance_threshold to the plane (inliers);
        4. keep the plane with the most inliers.

    The plane is a*x + b*y + c*z + d = 0, with (a, b, c) a unit normal pointing up (c > 0).

    Args:
        points: (N, 3) array of x, y, z coordinates in metres, N >= 3.
        distance_threshold: max distance from the plane to count as ground, in metres.
        max_iterations: number of random planes to try.
        max_tilt_deg: max angle between the plane normal and the vertical axis z.
        seed: random seed, so the result is reproducible.

    Returns:
        plane: (4,) array [a, b, c, d].
        ground_mask: (N,) boolean array, True for ground points.
            Use points[~ground_mask] to keep only the non-ground points.
    """
    raise NotImplementedError("Your turn! See lesson 03.")
