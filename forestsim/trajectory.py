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


def passes(cfg):
    """Straight passes of the walk: list of (y, facing, sweep). Facing is +90 or -90 deg, or 0 for both rows."""
    s, rows, d = cfg["plot.spacing_m"], cfg["plot.rows"], cfg["trajectory.row_distance_m"]
    pattern, sweep = cfg["trajectory.pattern"], cfg["trajectory.outer_sweep_deg"]
    if pattern == "lanes":
        ys = lane_positions(cfg)
        return [(ys[0], 90.0, sweep), *((y, 0.0, cfg["trajectory.inner_sweep_deg"]) for y in ys[1:-1]), (ys[-1], -90.0, sweep)]
    if pattern == "row_sides":
        return [p for r in range(rows) for p in ((r * s - d, 90.0, sweep), (r * s + d, -90.0, sweep))]
    if pattern == "one_side":
        return [(r * s - d, 90.0, sweep) for r in range(rows)]
    raise ValueError(f"Unknown walking pattern {pattern}")


def make_trajectory(cfg, index):
    """Serpentine walk along all passes. In the default pattern the device sweeps across both rows."""
    T = "trajectory."
    if cfg[T + "pattern"] == "loops":
        return make_loops(cfg, index)
    rng = cfg.rng("trajectory", index)
    x0 = -cfg[T + "lane_margin_m"]
    x1 = (cfg["plot.trees_per_row"] - 1) * cfg["plot.spacing_m"] + cfg[T + "lane_margin_m"]

    walk = passes(cfg)
    corners, legs = [], []          # legs: lane, walking heading, sideways offset, sweep amplitude (deg)
    for i, (y, facing, sweep) in enumerate(walk):
        forward = i % 2 == 0
        corners += [(x0, y), (x1, y)] if forward else [(x1, y), (x0, y)]
        heading = 0.0 if forward else 180.0
        side = 0.0 if facing == 0 else (facing - heading + 180) % 360 - 180
        legs.append((i, heading, side, sweep))
        if i < len(walk) - 1:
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


def make_loops(cfg, index):
    """Walk a full circle around every tree in turn, always facing it (experiment E5).

    Each circle starts and ends beside the tree, so the way to the next tree runs parallel to the row.
    """
    rng = cfg.rng("trajectory", index)
    T, s, r = "trajectory.", cfg["plot.spacing_m"], cfg["trajectory.loop_radius_m"]
    n, turn = cfg["plot.trees_per_row"], np.linspace(0, 2 * np.pi, 361) - np.pi / 2
    pts, target = [], []
    for row in range(cfg["plot.rows"]):
        cols = range(n) if row % 2 == 0 else range(n - 1, -1, -1)
        if row:                                 # walk around the end of the row, clear of its trunks
            end = pts[-1][0] + (s / 2 if row % 2 else -s / 2)
            for y in ((row - 1) * s - r, row * s - r):
                pts.append((end, y))
                target.append((end, y + s))
        for col in cols:
            c = np.array([col * s, row * s])
            pts += [tuple(c + r * np.array([np.cos(a), np.sin(a)])) for a in turn]
            target += [tuple(c)] * len(turn)
    pts, target = np.array(pts), np.array(target)
    cum = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
    keep = np.concatenate([[True], np.diff(cum) > 1e-9])
    pts, target, cum = pts[keep], target[keep], cum[keep]
    rate = cfg["sensor.frame_rate_hz"]
    t = np.arange(int(cum[-1] / cfg[T + "speed_m_s"] * rate)) / rate
    dist = t * cfg[T + "speed_m_s"]
    xy = np.stack([np.interp(dist, cum, pts[:, i]) for i in range(2)], -1)
    aim = target[np.clip(np.searchsorted(cum, dist, side="right"), 0, len(cum) - 1)]
    look = np.unwrap(np.arctan2(aim[:, 1] - xy[:, 1], aim[:, 0] - xy[:, 0]))
    yaw = gaussian_filter1d(look, cfg[T + "turn_smooth_s"] * rate, mode="nearest")
    return _with_gait(cfg, t, xy, yaw, np.zeros(len(t), int), rng.uniform(0, 2 * np.pi, 3), float(cum[-1]))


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
