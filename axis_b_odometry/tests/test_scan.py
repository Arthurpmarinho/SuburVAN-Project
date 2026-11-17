import dataclasses

import numpy as np
import pytest

from odometry.datatypes.imu_sample import ImuSample
from odometry.datatypes.scan import Scan


def make_imu(timestamp_ns=1_000):
    return ImuSample(
        timestamp_ns=timestamp_ns,
        angular_velocity=np.zeros(3),
        linear_acceleration=np.array([0.0, 0.0, 9.81]),
    )


def make_scan(**overrides):
    values = dict(
        timestamp_ns=1_000,
        points=np.zeros((5, 3)),
        point_times_ns=np.arange(5, dtype=np.int64),
        imu_samples=[],
    )
    values.update(overrides)
    return Scan(**values)



def test_valid_scan_keeps_its_fields():
    imu = make_imu()
    points = np.arange(15, dtype=np.float64).reshape(5, 3)
    scan = make_scan(points=points, imu_samples=[imu, imu])
    assert scan.timestamp_ns == 1_000
    assert np.allclose(scan.points, np.arange(15).reshape(5, 3))
    assert np.array_equal(scan.point_times_ns, np.arange(5))
    assert len(scan.imu_samples) == 2
    assert scan.imu_samples[0] is imu


def test_empty_imu_list_is_valid():
    assert make_scan(imu_samples=[]).imu_samples == []


def test_empty_scan_is_valid():
    scan = make_scan(
        points=np.zeros((0, 3)),
        point_times_ns=np.zeros(0, dtype=np.int64),
    )
    assert len(scan.points) == 0



def test_accepts_numpy_integer_timestamp():
    assert make_scan(timestamp_ns=np.int64(7)).timestamp_ns == 7


@pytest.mark.parametrize("bad", [1.5, "10", None, True])
def test_rejects_bad_timestamp(bad):
    with pytest.raises(TypeError):
        make_scan(timestamp_ns=bad)



@pytest.mark.parametrize(
    "bad",
    [np.zeros((5, 2)), np.zeros(5), np.zeros((5, 3, 1)), [[0.0, 0.0, 0.0]] * 5],
)
def test_rejects_bad_points_shape(bad):
    with pytest.raises(ValueError):
        make_scan(points=bad)


@pytest.mark.parametrize("bad_value", [np.nan, np.inf, -np.inf])
def test_rejects_non_finite_points(bad_value):
    points = np.zeros((5, 3))
    points[2, 1] = bad_value
    with pytest.raises(ValueError):
        make_scan(points=points)



def test_rejects_point_times_with_wrong_length():
    with pytest.raises(ValueError):
        make_scan(point_times_ns=np.arange(4, dtype=np.int64))


def test_rejects_point_times_that_are_not_1d():
    with pytest.raises(ValueError):
        make_scan(point_times_ns=np.zeros((5, 1), dtype=np.int64))


def test_rejects_float_point_times():
    with pytest.raises(ValueError):
        make_scan(point_times_ns=np.arange(5, dtype=np.float64))



def test_rejects_imu_samples_that_are_not_a_list():
    with pytest.raises(TypeError):
        make_scan(imu_samples=make_imu())


def test_rejects_imu_samples_with_wrong_items():
    with pytest.raises(TypeError):
        make_scan(imu_samples=[1, 2])


def test_rejects_mixed_valid_and_invalid_imu_items():
    with pytest.raises(TypeError):
        make_scan(imu_samples=[make_imu(), "not an imu sample"])


def test_scan_is_frozen():
    scan = make_scan()
    with pytest.raises(dataclasses.FrozenInstanceError):
        scan.timestamp_ns = 5


def test_points_are_read_only():
    scan = make_scan()
    with pytest.raises(ValueError):
        scan.points[0, 0] = 1.0


def test_point_times_are_read_only():
    scan = make_scan()
    with pytest.raises(ValueError):
        scan.point_times_ns[0] = 1


def test_copy_of_points_can_be_edited():
    scan = make_scan()
    editable = scan.points.copy()
    editable[0, 0] = 1.0
    assert scan.points[0, 0] == 0.0