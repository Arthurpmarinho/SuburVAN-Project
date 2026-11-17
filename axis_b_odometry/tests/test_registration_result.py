import dataclasses

import numpy as np
import pytest

from odometry.datatypes.pose import Pose
from odometry.datatypes.registration_result import RegistrationResult


def make(**overrides):
    values = dict(
        pose=Pose.identity(),
        fitness=0.85,
        inliers=1200,
        residual=0.05,
        iterations=12,
        converged=True,
    )
    values.update(overrides)
    return RegistrationResult(**values)


def test_valid_result_keeps_its_fields():
    result = make()
    assert result.fitness == 0.85
    assert result.inliers == 1200
    assert result.residual == 0.05
    assert result.iterations == 12
    assert result.converged is True
    assert np.allclose(result.pose.as_matrix(), np.eye(4))


def test_boundary_values_are_valid():
    make(fitness=0.0, inliers=0, residual=0.0, iterations=0, converged=False)
    make(fitness=1.0)


def test_rejects_pose_that_is_not_a_pose():
    with pytest.raises(TypeError):
        make(pose=np.eye(4))


@pytest.mark.parametrize("bad", [-0.1, 1.1, float("nan")])
def test_rejects_bad_fitness(bad):
    with pytest.raises(ValueError):
        make(fitness=bad)


@pytest.mark.parametrize("bad", [-1, 1.5, True, None])
def test_rejects_bad_inliers(bad):
    with pytest.raises(ValueError):
        make(inliers=bad)


@pytest.mark.parametrize("bad", [-0.5, float("nan"), float("inf")])
def test_rejects_bad_residual(bad):
    with pytest.raises(ValueError):
        make(residual=bad)


@pytest.mark.parametrize("bad", [-1, 2.5, False])
def test_rejects_bad_iterations(bad):
    with pytest.raises(ValueError):
        make(iterations=bad)


@pytest.mark.parametrize("bad", ["yes", 1, None])
def test_rejects_non_bool_converged(bad):
    with pytest.raises(TypeError):
        make(converged=bad)


def test_is_frozen():
    result = make()
    with pytest.raises(dataclasses.FrozenInstanceError):
        result.fitness = 0.5