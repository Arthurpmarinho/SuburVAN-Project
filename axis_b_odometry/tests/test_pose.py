import numpy as np
import pytest

from odometry.datatypes.pose import Pose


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