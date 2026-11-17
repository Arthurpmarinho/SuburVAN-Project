import dataclasses

import numpy as np
import pytest

from odometry.datatypes.imu_sample import ImuSample


def make(**overrides):
    values = dict(
        timestamp_ns=1_000,
        angular_velocity=np.array([0.0, 0.0, 0.1]),
        linear_acceleration=np.array([0.0, 0.0, 9.81]),
    )
    values.update(overrides)
    return ImuSample(**values)


def test_valid_sample_keeps_its_fields():
    sample = make()
    assert sample.timestamp_ns == 1_000
    assert np.allclose(sample.angular_velocity, [0.0, 0.0, 0.1])
    assert np.allclose(sample.linear_acceleration, [0.0, 0.0, 9.81])


def test_accepts_numpy_integer_timestamp():
    assert make(timestamp_ns=np.int64(5)).timestamp_ns == 5


def test_rejects_float_timestamp():
    with pytest.raises(TypeError):
        make(timestamp_ns=1.5)


def test_rejects_bool_timestamp():
    with pytest.raises(TypeError):
        make(timestamp_ns=True)


@pytest.mark.parametrize("bad", [np.zeros(2), np.zeros((3, 1)), [0.0, 0.0, 0.0]])
def test_rejects_bad_angular_velocity(bad):
    with pytest.raises(ValueError):
        make(angular_velocity=bad)


@pytest.mark.parametrize("bad", [np.zeros(4), np.zeros((1, 3)), [0.0, 0.0, 9.8]])
def test_rejects_bad_linear_acceleration(bad):
    with pytest.raises(ValueError):
        make(linear_acceleration=bad)


def test_rejects_nan_and_inf():
    with pytest.raises(ValueError):
        make(angular_velocity=np.array([0.0, np.nan, 0.0]))
    with pytest.raises(ValueError):
        make(linear_acceleration=np.array([0.0, 0.0, np.inf]))


def test_is_frozen():
    sample = make()
    with pytest.raises(dataclasses.FrozenInstanceError):
        sample.timestamp_ns = 5