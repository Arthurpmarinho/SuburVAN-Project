import numpy as np
import pytest

from odometry.datatypes.motion import Motion


def rot_z(degrees: float) -> np.ndarray:
    """4x4 matrix: rotation about z by `degrees`, no translation."""
    a = np.deg2rad(degrees)
    m = np.eye(4)
    m[0, 0], m[0, 1] = np.cos(a), -np.sin(a)
    m[1, 0], m[1, 1] = np.sin(a), np.cos(a)
    return m


def translation(x: float, y: float, z: float) -> np.ndarray:
    """4x4 matrix: pure translation, no rotation."""
    m = np.eye(4)
    m[:3, 3] = [x, y, z]
    return m


# --- construction and validation ---

def test_as_matrix_returns_same_matrix():
    m = np.eye(4)
    m[0, 3] = 1.5
    motion = Motion(m)
    assert np.allclose(motion.as_matrix(), m)


def test_as_matrix_returns_a_copy():
    motion = Motion(np.eye(4))
    out = motion.as_matrix()
    out[0, 3] = 99
    assert np.allclose(motion.as_matrix(), np.eye(4))


def test_rejects_wrong_shape():
    with pytest.raises(ValueError):
        Motion(np.eye(3))


def test_rejects_non_finite_values():
    m = np.eye(4)
    m[0, 3] = np.nan
    with pytest.raises(ValueError):
        Motion(m)


def test_rejects_bad_last_row():
    m = np.eye(4)
    m[3, 3] = 2
    with pytest.raises(ValueError):
        Motion(m)


def test_identity():
    assert np.allclose(Motion.identity().as_matrix(), np.eye(4))


def test_from_matrix_round_trip():
    m = rot_z(30) @ translation(1, 2, 3)
    assert np.allclose(Motion.from_matrix(m).as_matrix(), m)


# --- compose ---

def test_compose_two_translations_add_up():
    walk = Motion(translation(1, 0, 0))
    result = walk.compose(walk)
    assert np.allclose(result.as_matrix()[:3, 3], [2, 0, 0])


def test_compose_with_identity_changes_nothing():
    m = Motion(rot_z(90) @ translation(1, 2, 3))
    identity = Motion.identity()
    assert np.allclose(m.compose(identity).as_matrix(), m.as_matrix())
    assert np.allclose(identity.compose(m).as_matrix(), m.as_matrix())


def test_compose_order_matters():
    turn = Motion(rot_z(90))
    walk = Motion(translation(1, 0, 0))
    turn_then_walk = turn.compose(walk)
    walk_then_turn = walk.compose(turn)
    assert np.allclose(turn_then_walk.as_matrix()[:3, 3], [0, 1, 0])
    assert np.allclose(walk_then_turn.as_matrix()[:3, 3], [1, 0, 0])


def test_compose_rejects_non_motion():
    with pytest.raises(TypeError):
        Motion.identity().compose(np.eye(4))


# --- inverse ---

def test_inverse_undoes_motion():
    m = np.array([[0., -1., 0., 1.],
                  [1.,  0., 0., 2.],
                  [0.,  0., 1., 3.],
                  [0.,  0., 0., 1.]])
    motion = Motion(m)
    result = motion.compose(motion.inverse())
    assert np.allclose(result.as_matrix(), np.eye(4))
    result2 = motion.inverse().compose(motion)
    assert np.allclose(result2.as_matrix(), np.eye(4))


def test_inverse_matches_numpy_inverse():
    m = rot_z(37) @ translation(1, -2, 0.5)
    assert np.allclose(Motion(m).inverse().as_matrix(), np.linalg.inv(m))


# --- apply ---

def test_apply_translation_only():
    m = np.eye(4)
    m[0, 3] = 10
    result = Motion.from_matrix(m).apply([[5, 0, 0]])
    assert np.allclose(result, [[15, 0, 0]])


def test_apply_translation_in_y():
    result = Motion(translation(0, 2, 0)).apply([[1, 0, 0]])
    assert np.allclose(result, [[1, 2, 0]])


def test_apply_rotation_90_degrees():
    result = Motion(rot_z(90)).apply([[1, 0, 0]])
    assert np.allclose(result, [[0, 1, 0]])


def test_apply_many_points():
    result = Motion(translation(1, 1, 1)).apply([[0, 0, 0], [1, 2, 3], [-1, 0, 5]])
    assert result.shape == (3, 3)
    assert np.allclose(result, [[1, 1, 1], [2, 3, 4], [0, 1, 6]])


def test_apply_rejects_wrong_shape():
    motion = Motion.identity()
    with pytest.raises(ValueError):
        motion.apply([[1, 2]])        # (1, 2): columns wrong
    with pytest.raises(ValueError):
        motion.apply([1, 2, 3])       # 1D


# --- distance and angle ---

def test_distance_3_4_5():
    assert Motion(translation(3, 4, 0)).distance() == pytest.approx(5.0)


def test_distance_of_identity_is_zero():
    assert Motion.identity().distance() == 0.0


def test_angle_of_identity_is_zero():
    assert Motion.identity().angle() == pytest.approx(0.0)


def test_angle_90_degrees():
    assert Motion(rot_z(90)).angle() == pytest.approx(np.pi / 2)


def test_angle_180_degrees():
    assert Motion(rot_z(180)).angle() == pytest.approx(np.pi)


def test_angle_tiny_rotation_is_finite():
    angle = Motion(rot_z(1e-6)).angle()
    assert np.isfinite(angle)
    assert angle == pytest.approx(np.deg2rad(1e-6), abs=1e-6)


def test_angle_ignores_translation():
    assert Motion(translation(5, 5, 5)).angle() == pytest.approx(0.0)