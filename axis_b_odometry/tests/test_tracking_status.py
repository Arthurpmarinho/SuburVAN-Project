import pytest

from odometry.datatypes.tracking_status import TrackingStatus


def test_names_and_order():
    names = [status.name for status in TrackingStatus]
    assert names == ["INITIALISING", "FIRST_SCAN", "TRACKING", "LOST"]


def test_value_is_the_name():
    for status in TrackingStatus:
        assert status.value == status.name


def test_lookup_by_value():
    assert TrackingStatus("TRACKING") is TrackingStatus.TRACKING


def test_lookup_by_name():
    assert TrackingStatus["LOST"] is TrackingStatus.LOST


def test_unknown_value_raises_value_error():
    with pytest.raises(ValueError):
        TrackingStatus("XYZ")


def test_unknown_name_raises_key_error():
    with pytest.raises(KeyError):
        TrackingStatus["XYZ"]


def test_members_are_different():
    assert TrackingStatus.TRACKING != TrackingStatus.LOST