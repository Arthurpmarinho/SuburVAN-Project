"""Tests for odometry.filtering.crop_range.

Run with:  pytest tests/test_crop_range.py -v
"""

import numpy as np
import pytest

from odometry.filtering import crop_range


def test_far_points_are_removed():
    points = np.array([
        [10.0, 0.0, 0.0],    # 10 m  -> keep
        [0.0, 90.0, 0.0],    # 90 m  -> remove
        [-50.0, 0.0, 0.0],   # 50 m  -> keep (negative x is still 50 m away)
    ])
    result = crop_range(points, max_range=80.0)
    np.testing.assert_allclose(result, [[10.0, 0.0, 0.0], [-50.0, 0.0, 0.0]])


def test_distance_uses_all_three_coordinates():
    # (60, 60, 0) is about 84.9 m away, even though each coordinate is below 80.
    points = np.array([[60.0, 60.0, 0.0]])
    result = crop_range(points, max_range=80.0)
    assert result.shape == (0, 3)


def test_close_points_are_removed_with_min_range():
    points = np.array([
        [0.5, 0.5, 0.0],     # ~0.7 m -> hits the vehicle, remove
        [5.0, 0.0, 0.0],     # 5 m    -> keep
    ])
    result = crop_range(points, max_range=80.0, min_range=2.0)
    np.testing.assert_allclose(result, [[5.0, 0.0, 0.0]])


def test_order_of_kept_points_is_preserved():
    points = np.array([
        [3.0, 0.0, 0.0],
        [100.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
    ])
    result = crop_range(points, max_range=80.0)
    np.testing.assert_allclose(result, [[3.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])


def test_input_is_not_modified():
    points = np.array([[1.0, 0.0, 0.0], [100.0, 0.0, 0.0]])
    copy = points.copy()
    crop_range(points, max_range=80.0)
    np.testing.assert_array_equal(points, copy)


def test_empty_cloud_returns_empty():
    result = crop_range(np.empty((0, 3)), max_range=80.0)
    assert result.shape == (0, 3)


@pytest.mark.parametrize("max_range, min_range", [
    (0.0, 0.0),     # max must be positive
    (-5.0, 0.0),
    (10.0, -1.0),   # min cannot be negative
    (10.0, 10.0),   # min must be smaller than max
    (10.0, 20.0),
])
def test_invalid_ranges_raise(max_range, min_range):
    with pytest.raises(ValueError):
        crop_range(np.zeros((5, 3)), max_range=max_range, min_range=min_range)
