"""First pipeline stage: choose trustworthy zones and turn ranges into 3D points.

Uses only what the device would have: sensor outputs, the estimated pose and pipeline settings.
"""
import numpy as np

from ..geometry import grid_directions


def select_zones(cfg, frames):
    """Mask (frames, zones) of zones worth using, judged only from the sensor's own outputs."""
    r = frames.range
    keep = np.isfinite(r) & (r >= cfg["sensor.range_min_m"]) & (r <= cfg["pipeline.max_fit_range_m"])
    keep &= frames.signal >= cfg["pipeline.min_signal"]
    if cfg["pipeline.reject_if_second_return"]:
        keep &= ~frames.has_second
    return keep


def to_world(cfg, frames, keep, rot, pos):
    """Convert kept zones to world points with the given pose (mirrors ST's host-side transform).

    Returns ``(points, frame_index, zone_index)``.
    """
    f, z = np.nonzero(keep)
    local = grid_directions(cfg, 1).reshape(-1, 3)[z] * frames.range[f, z][:, None]
    return pos[f] + np.einsum("nij,nj->ni", rot[f], local), f, z
