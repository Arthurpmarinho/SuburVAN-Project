from enum import Enum

class KeyframeStatus(Enum):
    """Status of the keyframe. Values are internal to Axis B."""

    OK = "OK"                       # keyframe is valid and can be used for tracking
    DEGRADED = "DEGRADED"           # keyframe is degraded and should not be used for tracking
    RESET = "RESET"                 # keyframe is invalid and should be reset