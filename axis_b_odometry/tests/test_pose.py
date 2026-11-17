import numpy as np

import pytest

from odometry.datatypes.pose import Pose
from odometry.datatypes.motion import Motion


def test_identity_is_identity_matrix():
    assert np.allclose(Pose.identity().as_matrix(), np.eye(4))


def test_apply_translation_only():
    m = np.eye(4)
    m[0, 3] = 10
    result = Pose.from_matrix(m).apply([[5, 0, 0]])
    assert np.allclose(result, [[15, 0, 0]])


def test_from_matrix_rejects_wrong_shape():
    with pytest.raises(ValueError):
        Pose.from_matrix(np.eye(3))

def test_apply_rotation_90_degrees_about_z():
    m = np.array([  [0., -1., 0., 10.],
                    [1.,  0., 0.,  0.],
                    [0.,  0., 1.,  0.],
                    [0.,  0., 0.,  1.]])
    result = Pose.from_matrix(m).apply([[5, 0, 0]])
    assert np.allclose(result, [[10, 5, 0]])

def rot_z(degrees):
    a = np.deg2rad(degrees)
    m = np.eye(4)
    m[0, 0], m[0, 1] = np.cos(a), -np.sin(a)
    m[1, 0], m[1, 1] = np.sin(a), np.cos(a)
    return m


def at(x, y, z, yaw_deg=0.0):
    """4x4 pose at (x, y, z) rotated yaw_deg about z."""
    m = rot_z(yaw_deg)
    m[:3, 3] = [x, y, z]
    return m


def test_compose_walks_forward():
    pose = Pose.from_matrix(at(10, 0, 0))
    walk = Motion.from_matrix(at(2, 0, 0))
    assert np.allclose(pose.compose(walk).translation(), [12, 0, 0])


def test_compose_returns_new_pose():
    pose = Pose.from_matrix(at(10, 0, 0))
    pose.compose(Motion.from_matrix(at(2, 0, 0)))
    assert np.allclose(pose.translation(), [10, 0, 0])


def test_compose_rejects_non_motion():
    with pytest.raises(TypeError):
        Pose.identity().compose(Pose.identity())


def test_motion_to_simple():
    a = Pose.from_matrix(at(10, 0, 0))
    b = Pose.from_matrix(at(13, 0, 0))
    motion = a.motion_to(b)
    assert motion.distance() == pytest.approx(3.0)
    assert np.allclose(motion.as_matrix()[:3, 3], [3, 0, 0])


def test_motion_to_with_rotation_is_seen_from_vehicle():
    a = Pose.from_matrix(at(10, 0, 0, yaw_deg=90))
    b = Pose.from_matrix(at(10, 5, 0, yaw_deg=90))
    motion = a.motion_to(b)
    assert np.allclose(motion.as_matrix()[:3, 3], [5, 0, 0])   # 5 m forward
    assert motion.angle() == pytest.approx(0.0)


def test_compose_and_motion_to_are_inverse_operations():
    a = Pose.from_matrix(at(1, 2, 3, yaw_deg=30))
    b = Pose.from_matrix(at(-4, 0, 5, yaw_deg=75))
    assert np.allclose(a.compose(a.motion_to(b)).as_matrix(), b.as_matrix())


def test_motion_to_itself_is_identity():
    a = Pose.from_matrix(at(1, 2, 3, yaw_deg=30))
    motion = a.motion_to(a)
    assert motion.distance() == pytest.approx(0.0)
    assert motion.angle() == pytest.approx(0.0)


def test_motion_to_rejects_non_pose():
    with pytest.raises(TypeError):
        Pose.identity().motion_to(np.eye(4))