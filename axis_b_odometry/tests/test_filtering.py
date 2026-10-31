"""Tests for odometry.filtering.voxel_downsample.

Run with:  pytest tests/test_filtering.py -v
"""

import numpy as np
import pytest

from odometry.filtering import voxel_downsample


def test_points_in_same_voxel_become_their_mean():
    # Three points inside the same 1 m cube -> one point, the average of the three.
    points = np.array([
        [0.1, 0.1, 0.1],
        [0.3, 0.5, 0.2],
        [0.5, 0.3, 0.6],
    ])
    result = voxel_downsample(points, voxel_size=1.0)
    assert result.shape == (1, 3)
    np.testing.assert_allclose(result[0], [0.3, 0.3, 0.3])


def test_points_in_different_voxels_are_kept():
    points = np.array([
        [0.1, 0.1, 0.1],   # voxel (0, 0, 0)
        [1.5, 0.1, 0.1],   # voxel (1, 0, 0)
        [0.1, 0.1, 2.5],   # voxel (0, 0, 2)
    ])
    result = voxel_downsample(points, voxel_size=1.0)
    assert result.shape == (3, 3)
    # Order is not part of the contract, so compare sorted rows.
    np.testing.assert_allclose(np.sort(result, axis=0), np.sort(points, axis=0))


def test_negative_coordinates_use_floor_not_truncation():
    # -0.1 and +0.1 are in DIFFERENT 0.2 m voxels: floor(-0.5) = -1, floor(0.5) = 0.
    # Truncating toward zero (int(-0.5) = 0) would wrongly merge them.
    points = np.array([
        [-0.1, 0.0, 0.0],
        [0.1, 0.0, 0.0],
    ])
    result = voxel_downsample(points, voxel_size=0.2)
    assert result.shape == (2, 3)


def test_output_is_never_larger_than_input():
    rng = np.random.default_rng(seed=0)
    points = rng.uniform(-50, 50, size=(10_000, 3))
    result = voxel_downsample(points, voxel_size=0.2)
    assert result.ndim == 2 and result.shape[1] == 3
    assert 0 < len(result) <= len(points)


def test_dense_cloud_is_reduced():
    # 1000 points packed inside one 0.2 m cube -> exactly one point left.
    rng = np.random.default_rng(seed=1)
    points = rng.uniform(0.01, 0.19, size=(1000, 3))
    result = voxel_downsample(points, voxel_size=0.2)
    assert result.shape == (1, 3)
    np.testing.assert_allclose(result[0], points.mean(axis=0))


def test_empty_cloud_returns_empty():
    result = voxel_downsample(np.empty((0, 3)), voxel_size=0.2)
    assert result.shape == (0, 3)


@pytest.mark.parametrize("bad_size", [0.0, -0.2])
def test_non_positive_voxel_size_raises(bad_size):
    with pytest.raises(ValueError):
        voxel_downsample(np.zeros((5, 3)), voxel_size=bad_size)
