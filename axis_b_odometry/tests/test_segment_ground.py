"""Tests for odometry.filtering.segment_ground.

Run with:  pytest tests/test_segment_ground.py -v
"""

import numpy as np
import pytest

from odometry.filtering import segment_ground


def make_ground(rng, n, slope_deg=0.0, height=-1.8, noise=0.02):
    """Flat (or sloped along x) ground below the sensor, with a bit of noise."""
    x = rng.uniform(-30, 30, n)
    y = rng.uniform(-30, 30, n)
    z = height + np.tan(np.radians(slope_deg)) * x + rng.normal(0, noise, n)
    return np.column_stack([x, y, z])


def make_box(rng, n):
    """Points on obstacles, well above the ground (a parked car, a pole...)."""
    x = rng.uniform(5, 8, n)
    y = rng.uniform(-2, 2, n)
    z = rng.uniform(-1.0, 1.0, n)
    return np.column_stack([x, y, z])


def make_wall(rng, n):
    """A vertical wall at x = 15 m."""
    y = rng.uniform(-30, 30, n)
    z = rng.uniform(-1.8, 8.0, n)
    x = 15.0 + rng.normal(0, 0.02, n)
    return np.column_stack([x, y, z])


def test_flat_ground_is_found():
    rng = np.random.default_rng(0)
    ground = make_ground(rng, 2000)
    box = make_box(rng, 500)
    points = np.vstack([ground, box])

    _, mask = segment_ground(points, seed=0)

    assert mask.shape == (len(points),)
    assert mask.dtype == bool
    assert mask[:2000].mean() > 0.99      # almost all ground points marked as ground
    assert not mask[2000:].any()          # no obstacle point marked as ground


def test_plane_is_horizontal_unit_normal_pointing_up():
    rng = np.random.default_rng(1)
    points = make_ground(rng, 1000, height=-1.8)

    plane, _ = segment_ground(points, seed=0)
    a, b, c, d = plane

    np.testing.assert_allclose(np.linalg.norm([a, b, c]), 1.0, atol=1e-9)
    assert c > 0
    np.testing.assert_allclose([a, b, c], [0, 0, 1], atol=0.02)
    # z = -1.8  ->  0x + 0y + 1z + 1.8 = 0  ->  d ≈ 1.8
    np.testing.assert_allclose(d, 1.8, atol=0.05)


def test_sloped_ground_is_found():
    # A 5° slope: a fixed "z < -1.5" threshold would fail here, RANSAC does not.
    rng = np.random.default_rng(2)
    ground = make_ground(rng, 2000, slope_deg=5.0)
    box = make_box(rng, 300) + [0, 0, np.tan(np.radians(5.0)) * 6.5]
    points = np.vstack([ground, box])

    _, mask = segment_ground(points, seed=0)

    assert mask[:2000].mean() > 0.99
    assert not mask[2000:].any()


def test_wall_with_more_points_is_not_taken_as_ground():
    # The wall has MORE points than the ground. Without the tilt check,
    # RANSAC would pick the wall, because it is the biggest plane.
    rng = np.random.default_rng(3)
    ground = make_ground(rng, 1000)
    wall = make_wall(rng, 3000)
    points = np.vstack([ground, wall])

    plane, mask = segment_ground(points, seed=0)

    assert plane[2] > 0.9                  # normal close to vertical
    assert mask[:1000].mean() > 0.99
    assert mask[1000:].mean() < 0.05       # only the wall's foot touches the ground


def test_same_seed_gives_same_result():
    rng = np.random.default_rng(4)
    points = np.vstack([make_ground(rng, 500), make_box(rng, 200)])

    plane_1, mask_1 = segment_ground(points, seed=42)
    plane_2, mask_2 = segment_ground(points, seed=42)

    np.testing.assert_array_equal(plane_1, plane_2)
    np.testing.assert_array_equal(mask_1, mask_2)


def test_too_few_points_raises():
    with pytest.raises(ValueError):
        segment_ground(np.zeros((2, 3)))


@pytest.mark.parametrize("kwargs", [
    {"distance_threshold": 0.0},
    {"distance_threshold": -0.1},
    {"max_iterations": 0},
])
def test_invalid_parameters_raise(kwargs):
    rng = np.random.default_rng(5)
    with pytest.raises(ValueError):
        segment_ground(make_ground(rng, 100), **kwargs)
