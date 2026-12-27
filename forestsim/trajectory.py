"""True walking path and device orientation (plan 4.2, decision D1).

Sensor frame: x right, y down, z forward. World frame: z up, ground at z = 0.
"""
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation


@dataclass
class Trajectory:
    """Pose of the sensor at every used frame."""
    t: np.ndarray           # time (s)
    rot: np.ndarray         # sensor-to-world rotations (n, 3, 3)
    pos: np.ndarray         # sensor positions (n, 3)
    lane: np.ndarray        # lane number, or -1 while moving between lanes
    path_length: float      # metres walked


def look_rotation(yaw):
    """Rotation matrices of a level sensor looking along ``yaw`` (radians)."""
    c, s, o = np.cos(yaw), np.sin(yaw), np.zeros_like(yaw)
    right, down, fwd = np.stack([s, -c, o], -1), np.stack([o, o, o - 1], -1), np.stack([c, s, o], -1)
    return np.stack([right, down, fwd], -1)


def lane_positions(cfg):
    """y coordinate of each lane: one outside each outer row, one midway between neighbouring rows."""
    s, rows = cfg["plot.spacing_m"], cfg["plot.rows"]
    outer = cfg["trajectory.outer_lane_offset_m"]
    return np.concatenate([[-outer], (np.arange(rows - 1) + 0.5) * s, [(rows - 1) * s + outer]])


def make_trajectory(cfg, index):
    """Serpentine walk through all lanes, sweeping the device across both rows in the inner lanes."""
    T = "trajectory."
    rng = cfg.rng("trajectory", index)
    ys = lane_positions(cfg)
    x0 = -cfg[T + "lane_margin_m"]
    x1 = (cfg["plot.trees_per_row"] - 1) * cfg["plot.spacing_m"] + cfg[T + "lane_margin_m"]

    corners, legs = [], []          # legs: lane, walking heading, sideways offset, sweep amplitude (deg)
    for i, y in enumerate(ys):
        forward = i % 2 == 0
        corners += [(x0, y), (x1, y)] if forward else [(x1, y), (x0, y)]
        heading = 0.0 if forward else 180.0
        if 0 < i < len(ys) - 1:
            legs.append((i, heading, 0.0, cfg[T + "inner_sweep_deg"]))
        else:
            row_dir = 90.0 if i == 0 else -90.0
            legs.append((i, heading, row_dir - heading, cfg[T + "outer_sweep_deg"]))
        if i < len(ys) - 1:
            legs.append((-1, 90.0, 0.0, 0.0))
    corners = np.array(corners, float)
    seg = np.linalg.norm(np.diff(corners, axis=0), axis=1)
    cum = np.concatenate([[0], np.cumsum(seg)])

    speed, rate = cfg[T + "speed_m_s"], cfg["sensor.frame_rate_hz"]
    t = np.arange(int(cum[-1] / speed * rate)) / rate
    dist = t * speed
    leg = np.clip(np.searchsorted(cum, dist, side="right") - 1, 0, len(seg) - 1)
    lanes, head, side, amp = (np.array(v) for v in zip(*legs))
    sm = cfg[T + "turn_smooth_s"] * rate
    centre = gaussian_filter1d((head + side)[leg].astype(float), sm, mode="nearest")
    swing = gaussian_filter1d(amp[leg].astype(float), sm, mode="nearest")
    ph = rng.uniform(0, 2 * np.pi, 4)
    yaw = np.radians(centre + swing * np.sin(2 * np.pi * cfg[T + "sweep_hz"] * t + ph[0]))

    xy = np.stack([np.interp(dist, cum, corners[:, 0]), np.interp(dist, cum, corners[:, 1])], -1)
    return _with_gait(cfg, t, xy, yaw, lanes[leg], ph[1:], float(cum[-1]))


def make_loop(cfg, index, centre, radius):
    """Walk once around a single tree, always facing it (experiment E5 and verification)."""
    rng = cfg.rng("loop", index)
    length, speed, rate = 2 * np.pi * radius, cfg["trajectory.speed_m_s"], cfg["sensor.frame_rate_hz"]
    t = np.arange(int(length / speed * rate)) / rate
    a = t * speed / radius
    xy = np.asarray(centre) + radius * np.stack([np.cos(a), np.sin(a)], -1)
    return _with_gait(cfg, t, xy, a + np.pi, np.zeros(len(t), int), rng.uniform(0, 2 * np.pi, 3), length)


def _with_gait(cfg, t, xy, yaw, lanes, phase, length):
    """Add bob and wobble to a smooth path, then keep every n-th frame."""
    T = "trajectory."
    gait = 2 * np.pi * cfg[T + "gait_hz"] * t
    pos = np.column_stack([xy, cfg[T + "device_height_m"] + cfg[T + "bob_amp_m"] * np.sin(gait + phase[0])])
    w = np.radians(cfg[T + "wobble_deg"])
    pitch, roll = w * np.sin(gait + phase[1]), w * np.sin(gait / 2 + phase[2])   # roll once per left-right stride
    wobble = Rotation.from_euler("xz", np.stack([pitch, roll], -1)).as_matrix()
    k = slice(None, None, cfg[T + "frame_decimation"])
    return Trajectory(t[k], (look_rotation(yaw) @ wobble)[k], pos[k], lanes[k], length)
