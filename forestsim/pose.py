"""Phone AR tracking error model (plan 4.4, decisions D2 and D3).

Position drift, gyro noise and gyro bias are random and add up over the walk, so turning the phone back
does not undo them. Only the gyro scale-factor error cancels when the phone turns back.
"""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def gauss_markov(rng, step, corr, std, dims=1):
    """Slowly wandering random signal with the given std; ``step`` is the time or distance per sample."""
    keep = np.exp(-step / corr)
    kick = std * np.sqrt(1 - keep ** 2)[:, None] * rng.normal(size=(len(step), dims))
    out = np.empty((len(step), dims))
    x = std * rng.normal(size=dims)
    for i in range(len(step)):
        x = keep[i] * x + kick[i]
        out[i] = x
    return out


def heading_error(cfg, rng, dt, yaw_change_deg, turned_deg, dist):
    """Accumulated heading error (deg) at each frame.

    ``yaw_change_deg`` is the signed heading change since the last frame; ``turned_deg`` is the total
    rotation in any direction, used only by the optional pessimistic turning term.
    """
    P = "pose."
    steps = rng.uniform(-1, 1) * cfg[P + "gyro_scale_max"] * yaw_change_deg
    if cfg["layers.heading_turn_random"]:
        steps = steps + rng.spawn(1)[0].normal(size=len(dt)) * cfg[P + "yaw_drift_per_deg"] * np.sqrt(turned_deg)
    steps = steps + rng.normal(size=len(dt)) * cfg[P + "gyro_arw_deg_sqrt_s"] * np.sqrt(dt)
    steps += gauss_markov(rng, dt, cfg[P + "gyro_bias_corr_s"], cfg[P + "gyro_bias_std_deg_s"])[:, 0] * dt
    steps += rng.choice([-1, 1]) * cfg[P + "yaw_drift_deg_per_m"] * dist
    return np.cumsum(steps)


def jump_shift(cfg, rng, t):
    """Shift (n, 3) from sudden jumps, as when AR tracking relocalises. A jump stays until the end."""
    P, out = "pose.", np.zeros((len(t), 3))
    when = t[0] + rng.exponential(cfg[P + "jump_interval_s"])
    while when <= t[-1]:
        out[t >= when] += _random_vector(rng, rng.uniform(*cfg[P + "jump_size_m"]))
        when += rng.exponential(cfg[P + "jump_interval_s"])
    return out


def _random_vector(rng, length):
    v = rng.normal(size=3)
    return v / np.linalg.norm(v) * length


def estimate_pose(cfg, rng, t, rot, pos):
    """Return the ``(rot, pos)`` the phone would report for the true poses given."""
    P = "pose."
    true = Rotation.from_matrix(rot)
    rel = true[:-1].inv() * true[1:]
    turned = np.concatenate([[0], np.degrees(rel.magnitude())])
    look = np.unwrap(np.arctan2(rot[:, 1, 2], rot[:, 0, 2]))
    yaw_change = np.degrees(np.diff(look, prepend=look[0]))
    dt = np.diff(t, prepend=t[0])

    if cfg["layers.sync"]:
        late = np.clip(t + cfg[P + "sync_s"], t[0], t[-1])
        true = Slerp(t, true)(late)
        pos = np.stack([np.interp(late, t, pos[:, i]) for i in range(3)], -1)

    move = np.diff(pos, axis=0, prepend=pos[:1])
    dist = np.linalg.norm(move[:, :2], axis=1)
    yaw = np.zeros(len(t))
    if cfg["layers.heading_drift"]:
        yaw = np.radians(heading_error(cfg, rng, dt, yaw_change, turned, dist))
    spin = Rotation.from_euler("z", yaw[:, None])
    est_move = spin.apply(move)                 # a wrong heading also bends the reported path
    if cfg["layers.position_drift"]:
        wander = gauss_markov(rng, dist, cfg[P + "drift_corr_m"], cfg[P + "drift_frac"], 2)
        est_move[:, :2] += wander * dist[:, None]
    est_pos, est_rot = pos[0] + np.cumsum(est_move, axis=0), spin * true

    if cfg["layers.extrinsic"]:
        est_pos = est_pos + est_rot.apply(_random_vector(rng, cfg[P + "extrinsic_pos_m"]))
        est_rot = est_rot * Rotation.from_rotvec(_random_vector(rng, np.radians(cfg[P + "extrinsic_rot_deg"])))
    if cfg["layers.jitter"]:
        est_pos = est_pos + rng.normal(0, cfg[P + "jitter_pos_m"], est_pos.shape)
        est_rot = est_rot * Rotation.from_rotvec(np.radians(rng.normal(0, cfg[P + "jitter_rot_deg"], est_pos.shape)))
    if cfg["layers.pose_jumps"]:
        est_pos = est_pos + jump_shift(cfg, rng.spawn(1)[0], t)
    return est_rot.as_matrix(), est_pos
