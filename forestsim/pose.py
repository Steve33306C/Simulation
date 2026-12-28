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


def heading_error(cfg, rng, dt, yaw_change_deg, turned_deg, dist, turn_rng=None):
    """Accumulated heading error (deg) at each frame.

    ``yaw_change_deg`` is the signed heading change since the last frame; ``turned_deg`` is the total
    rotation in any direction, used only by the optional pessimistic turning term, which draws from
    ``turn_rng``.
    """
    P = "pose."
    steps = rng.uniform(-1, 1) * cfg[P + "gyro_scale_max"] * yaw_change_deg
    if cfg["layers.heading_turn_random"]:
        steps = steps + (turn_rng or rng.spawn(1)[0]).normal(size=len(dt)) * cfg[P + "yaw_drift_per_deg"] * np.sqrt(turned_deg)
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
    """Return the ``(rot, pos)`` the phone would report for the true poses given.

    Random numbers are drawn for every layer, also when it is off, so that switching one layer leaves the
    errors of the others exactly the same.
    """
    P = "pose."
    turn_rng, jump_rng = rng.spawn(2)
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
    heading = heading_error(cfg, rng, dt, yaw_change, turned, dist, turn_rng)
    if cfg["layers.heading_drift"]:
        yaw = np.radians(heading)
    spin = Rotation.from_euler("z", yaw[:, None])
    est_move = spin.apply(move)                 # a wrong heading also bends the reported path
    wander = gauss_markov(rng, dist, cfg[P + "drift_corr_m"], cfg[P + "drift_frac"], 2)
    if cfg["layers.position_drift"]:
        est_move[:, :2] += wander * dist[:, None]
    est_pos, est_rot = pos[0] + np.cumsum(est_move, axis=0), spin * true

    offset, tilt = _random_vector(rng, cfg[P + "extrinsic_pos_m"]), _random_vector(rng, np.radians(cfg[P + "extrinsic_rot_deg"]))
    if cfg["layers.extrinsic"]:
        est_pos = est_pos + est_rot.apply(offset)
        est_rot = est_rot * Rotation.from_rotvec(tilt)
    shake, shake_rot = (rng.normal(0, cfg[P + k], est_pos.shape) for k in ("jitter_pos_m", "jitter_rot_deg"))
    if cfg["layers.jitter"]:
        est_pos = est_pos + shake
        est_rot = est_rot * Rotation.from_rotvec(np.radians(shake_rot))
    if cfg["layers.pose_jumps"]:
        est_pos = est_pos + jump_shift(cfg, jump_rng, t)
    return est_rot.as_matrix(), est_pos
