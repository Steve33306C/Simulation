"""Phone AR tracking error model (plan 4.4, decisions D2 and D3).

Drift is random and is integrated, like the error of a real IMU-based tracker: turning the phone back
to an earlier direction does not undo it.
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


def heading_error(cfg, rng, dt, turned_deg, dist):
    """Accumulated heading error (deg) from random turning error, gyro noise and wandering gyro bias."""
    P = "pose."
    steps = rng.normal(size=len(dt)) * cfg[P + "yaw_drift_per_deg"] * np.sqrt(turned_deg)
    steps += rng.normal(size=len(dt)) * cfg[P + "gyro_arw_deg_sqrt_s"] * np.sqrt(dt)
    steps += gauss_markov(rng, dt, cfg[P + "gyro_bias_corr_s"], cfg[P + "gyro_bias_std_deg_s"])[:, 0] * dt
    steps += rng.choice([-1, 1]) * cfg[P + "yaw_drift_deg_per_m"] * dist
    return np.cumsum(steps)


def _random_vector(rng, length):
    v = rng.normal(size=3)
    return v / np.linalg.norm(v) * length


def estimate_pose(cfg, rng, t, rot, pos):
    """Return the ``(rot, pos)`` the phone would report for the true poses given."""
    P = "pose."
    true = Rotation.from_matrix(rot)
    rel = true[:-1].inv() * true[1:]
    turned = np.concatenate([[0], np.degrees(rel.magnitude())])
    dt = np.diff(t, prepend=t[0])

    if cfg["layers.sync"]:
        late = np.clip(t + cfg[P + "sync_s"], t[0], t[-1])
        true = Slerp(t, true)(late)
        pos = np.stack([np.interp(late, t, pos[:, i]) for i in range(3)], -1)

    move = np.diff(pos, axis=0, prepend=pos[:1])
    dist = np.linalg.norm(move[:, :2], axis=1)
    yaw = np.zeros(len(t))
    if cfg["layers.heading_drift"]:
        yaw = np.radians(heading_error(cfg, rng, dt, turned, dist))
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
    return est_rot.as_matrix(), est_pos
