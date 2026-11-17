from enum import Enum


class TrackingStatus(Enum):
    """Phase of the odometry. Values are internal to Axis B."""

    INITIALISING = "INITIALISING"       # waiting for the vehicle to be still, no map yet
    FIRST_SCAN = "FIRST_SCAN"           # ready to seed the local map with the next good scan
    TRACKING = "TRACKING"               # normal operation: every scan is aligned with ICP
    LOST = "LOST"                       # too many bad scans in a row; the map will be reset