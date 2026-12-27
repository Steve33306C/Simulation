"""Sensor properties known from the datasheet. Shared by the simulated sensor and the pipeline."""
import numpy as np


def grid_directions(cfg, per_zone):
    """Unit vectors in the sensor frame, ``per_zone`` samples per zone side, equal steps in angle.

    Shape (rows, columns, 3). Sensor frame: x right, y down, z forward.
    """
    nh, nv = cfg["sensor.zones_h"] * per_zone, cfg["sensor.zones_v"] * per_zone
    a = np.radians(((np.arange(nh) + 0.5) / nh - 0.5) * cfg["sensor.fov_h_deg"])
    b = np.radians(((np.arange(nv) + 0.5) / nv - 0.5) * cfg["sensor.fov_v_deg"])
    d = np.stack([np.broadcast_to(np.tan(a), (nv, nh)), np.broadcast_to(np.tan(b)[:, None], (nv, nh)), np.ones((nv, nh))], -1)
    return d / np.linalg.norm(d, axis=-1, keepdims=True)


def noise_std(cfg, r):
    """Temporal noise std (m) at range ``r``, scaled for exposure (D5)."""
    base = np.where(r < cfg["sensor.noise_split_m"], cfg["sensor.noise_short_m"], cfg["sensor.noise_long_frac"] * r)
    return base * (cfg["sensor.exposure_ref_ms"] / cfg["sensor.exposure_ms"]) ** cfg["sensor.exposure_exponent"]
