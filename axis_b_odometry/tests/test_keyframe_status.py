import pytest

from odometry.datatypes.keyframe_status import KeyframeStatus


def test_names_and_order():
    names = [status.name for status in KeyframeStatus]
    assert names == ["OK", "DEGRADED", "RESET"]


def test_value_is_the_name():
    for status in KeyframeStatus:
        assert status.value == status.name


def test_lookup_by_value():
    assert KeyframeStatus("DEGRADED") is KeyframeStatus.DEGRADED


def test_lookup_by_name():
    assert KeyframeStatus["RESET"] is KeyframeStatus.RESET


def test_unknown_value_raises_value_error():
    with pytest.raises(ValueError):
        KeyframeStatus("BROKEN")


def test_unknown_name_raises_key_error():
    with pytest.raises(KeyError):
        KeyframeStatus["BROKEN"]