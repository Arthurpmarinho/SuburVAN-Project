import dataclasses

import numpy as np
import pytest

from odometry.datatypes.keyframe import Keyframe
from odometry.datatypes.keyframe_status import KeyframeStatus
from odometry.datatypes.pose import Pose


def make(**overrides):
    # Fresh cloud every call: Keyframe locks the array it receives.
    values = dict(
        id=0,
        timestamp_ns=1_000,
        pose=Pose.identity(),
        cloud=np.zeros((5, 3)),
        status=KeyframeStatus.OK,
    )
    values.update(overrides)
    return Keyframe(**values)


# --- valid keyframes ---

def test_valid_keyframe_keeps_its_fields():
    cloud = np.arange(15, dtype=np.float64).reshape(5, 3)
    keyframe = make(id=3, timestamp_ns=2_000, cloud=cloud, fitness=0.9)
    assert keyframe.id == 3
    assert keyframe.timestamp_ns == 2_000
    assert np.allclose(keyframe.pose.as_matrix(), np.eye(4))
    assert np.allclose(keyframe.cloud, np.arange(15).reshape(5, 3))
    assert keyframe.status is KeyframeStatus.OK
    assert keyframe.fitness == 0.9


def test_fitness_defaults_to_none():
    assert make().fitness is None


def test_status_is_required():
    with pytest.raises(TypeError):
        Keyframe(
            id=0,
            timestamp_ns=1_000,
            pose=Pose.identity(),
            cloud=np.zeros((5, 3)),
        )


def test_empty_cloud_is_valid():
    assert len(make(cloud=np.zeros((0, 3))).cloud) == 0


@pytest.mark.parametrize("status", list(KeyframeStatus))
def test_accepts_every_status(status):
    assert make(status=status).status is status


# --- id ---

@pytest.mark.parametrize("bad", [-1, 1.5, True, None, "0"])
def test_rejects_bad_id(bad):
    with pytest.raises(ValueError):
        make(id=bad)


def test_accepts_numpy_integer_id():
    assert make(id=np.int64(4)).id == 4


# --- timestamp_ns ---

@pytest.mark.parametrize("bad", [1.5, "1000", None, True])
def test_rejects_bad_timestamp(bad):
    with pytest.raises(TypeError):
        make(timestamp_ns=bad)


# --- pose ---

def test_rejects_pose_that_is_not_a_pose():
    with pytest.raises(TypeError):
        make(pose=np.eye(4))


# --- cloud ---

@pytest.mark.parametrize(
    "bad", [np.zeros((5, 2)), np.zeros(5), np.zeros((5, 3, 1)), [[0.0, 0.0, 0.0]]]
)
def test_rejects_bad_cloud_shape(bad):
    with pytest.raises(ValueError):
        make(cloud=bad)


@pytest.mark.parametrize("bad_value", [np.nan, np.inf])
def test_rejects_non_finite_cloud(bad_value):
    cloud = np.zeros((5, 3))
    cloud[1, 1] = bad_value
    with pytest.raises(ValueError):
        make(cloud=cloud)


def test_cloud_is_read_only():
    keyframe = make()
    with pytest.raises(ValueError):
        keyframe.cloud[0, 0] = 1.0


# --- status ---

@pytest.mark.parametrize("bad", ["OK", 0, None])
def test_rejects_status_that_is_not_an_enum(bad):
    with pytest.raises(TypeError):
        make(status=bad)


# --- fitness ---

@pytest.mark.parametrize("good", [None, 0.0, 0.5, 1.0])
def test_accepts_good_fitness(good):
    assert make(fitness=good).fitness == good


@pytest.mark.parametrize("bad", [-0.1, 1.1, float("nan")])
def test_rejects_bad_fitness(bad):
    with pytest.raises(ValueError):
        make(fitness=bad)


# --- immutability ---

def test_keyframe_is_frozen():
    keyframe = make()
    with pytest.raises(dataclasses.FrozenInstanceError):
        keyframe.id = 7