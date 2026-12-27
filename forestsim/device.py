"""The boundary between simulator and pipeline: everything the real device would hand over, nothing more."""
from dataclasses import dataclass

import numpy as np


@dataclass
class SensorFrames:
    """What the lidar chip reports, (frames, zones)."""
    range: np.ndarray           # measured range (m), nan = no return
    signal: np.ndarray          # signal-strength proxy, 0 to 1
    has_second: np.ndarray      # True when a second surface was reported
    second_range: np.ndarray    # its measured range (m), nan = none


@dataclass
class DeviceOutput:
    """The only input the pipeline accepts."""
    frames: SensorFrames        # ranges, with the bench calibration already applied when it is enabled
    rot: np.ndarray             # phone's estimated sensor-to-world rotations (n, 3, 3)
    pos: np.ndarray             # phone's estimated sensor positions (n, 3)
    t: np.ndarray               # timestamps (s)
