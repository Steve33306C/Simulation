"""VL53L9CX zone model: sub-rays, mixing rule and switchable error layers (plan 4.3)."""
from dataclasses import dataclass

import numpy as np

RULES = ("first_peak", "mean", "strongest_peak")


def _directions(cfg, per_zone):
    """Unit vectors on a grid of ``per_zone`` samples per zone side, equal steps in angle."""
    nh, nv = cfg["sensor.zones_h"] * per_zone, cfg["sensor.zones_v"] * per_zone
    a = np.radians(((np.arange(nh) + 0.5) / nh - 0.5) * cfg["sensor.fov_h_deg"])
    b = np.radians(((np.arange(nv) + 0.5) / nv - 0.5) * cfg["sensor.fov_v_deg"])
    d = np.stack([np.broadcast_to(np.tan(a), (nv, nh)), np.broadcast_to(np.tan(b)[:, None], (nv, nh)), np.ones((nv, nh))], -1)
    return d / np.linalg.norm(d, axis=-1, keepdims=True)


def zone_directions(cfg):
    """Centre direction of each zone in the sensor frame, (zones, 3), row by row."""
    return _directions(cfg, 1).reshape(-1, 3)


def subray_directions(cfg):
    """Sub-ray directions in the sensor frame, (zones, n*n, 3)."""
    n, nv, nh = cfg["sensor.subrays"], cfg["sensor.zones_v"], cfg["sensor.zones_h"]
    d = _directions(cfg, n).reshape(nv, n, nh, n, 3)
    return d.transpose(0, 2, 1, 3, 4).reshape(nv * nh, n * n, 3)


def combine_subrays(depth, cos_inc, hit_id, gap, min_weight, max_range=np.inf):
    """Fast version of ``combine_full`` (same arguments and result).

    A zone whose depths all lie within ``gap`` is one surface, so it needs a plain mean and no sorting.
    Zones with nothing closer than ``max_range`` cannot give a valid return and are left empty.
    """
    z = len(depth)
    near, far = depth.min(1), depth.max(1)
    seen = np.isfinite(near) & (near <= max_range)
    simple = seen & (far <= near + gap)
    out = {"ranges": np.full((len(RULES), z), np.nan), "span": np.full(z, np.inf),
           "cos": np.full(z, np.nan), "hit_id": np.full(z, -1, np.int64)}
    out["ranges"][:, simple] = depth[simple].mean(1, dtype=np.float64)
    out["span"][simple] = far[simple] - near[simple]
    out["cos"][simple] = cos_inc[simple].mean(1, dtype=np.float64)
    out["hit_id"][simple] = hit_id[simple, depth[simple].argmin(1)]
    rest = seen & ~simple
    if rest.any():
        full = combine_full(depth[rest], cos_inc[rest], hit_id[rest], gap, min_weight)
        for k, v in full.items():
            out[k][..., rest] = v
    return out


def combine_full(depth, cos_inc, hit_id, gap, min_weight):
    """Reduce sub-ray depths (zones, m) to one return per zone under each mixing rule.

    Misses are ``inf``. Returns a dict with ranges ``(3, zones)`` in RULES order (nan = no return),
    the depth ``span`` (inf when part of the zone hits nothing), and the incidence cosine and hit ID
    of the first-peak surface.
    """
    z, m = depth.shape
    order = np.argsort(depth, axis=1)
    d = np.take_along_axis(depth, order, 1)
    ok = np.isfinite(d)
    with np.errstate(invalid="ignore"):
        lab = np.concatenate([np.zeros((z, 1), int), np.cumsum(np.diff(d, axis=1) > gap, axis=1)], 1)
    flat = (lab + m * np.arange(z)[:, None]).ravel()

    def total(v):
        return np.bincount(flat, v.ravel(), z * m).reshape(z, m)

    weight, dsum = total(ok.astype(float)), total(np.where(ok, d, 0))
    csum = total(np.where(ok, np.take_along_axis(cos_inc, order, 1), 0))
    big = weight >= min_weight * m
    strongest = weight.argmax(1)
    first = np.where(big.any(1), big.argmax(1), strongest)
    row = np.arange(z)
    hits = ok.sum(1)
    with np.errstate(invalid="ignore", divide="ignore"):
        ranges = np.stack([dsum[row, first] / weight[row, first], dsum.sum(1) / hits,
                           dsum[row, strongest] / weight[row, strongest]])
        cos = csum[row, first] / weight[row, first]
        span = np.where(hits == m, d[:, -1] - d[:, 0], np.inf)
    ids = np.take_along_axis(hit_id, order, 1)[row, (lab == first[:, None]).argmax(1)]
    return {"ranges": ranges, "span": span, "cos": cos, "hit_id": np.where(hits > 0, ids, -1)}


@dataclass
class Device:
    """Fixed errors of one physical sensor, drawn once."""
    zone_offset: np.ndarray
    offset: float
    scale: float


def draw_device(cfg, rng):
    """Draw one uncalibrated sensor within the datasheet limits."""
    zones = cfg["sensor.zones_h"] * cfg["sensor.zones_v"]
    return Device(rng.normal(0, cfg["sensor.zone_offset_std_m"], zones),
                  rng.uniform(-1, 1) * cfg["sensor.offset_max_m"], rng.uniform(-1, 1) * cfg["sensor.scale_max"])


def noise_std(cfg, r):
    """Temporal noise std (m) at range ``r``, scaled for exposure (D5)."""
    base = np.where(r < cfg["sensor.noise_split_m"], cfg["sensor.noise_short_m"], cfg["sensor.noise_long_frac"] * r)
    return base * (cfg["sensor.exposure_ref_ms"] / cfg["sensor.exposure_ms"]) ** cfg["sensor.exposure_exponent"]


def measure(cfg, rng, device, clean, span, cos_inc):
    """Turn clean zone ranges (frames, zones) into measured ranges.

    Returns ``(range, mixed)``; invalid zones are nan. Each error layer can be switched off.
    """
    r = clean.astype(np.float64)
    lo, hi = cfg["sensor.range_min_m"], cfg["sensor.range_max_m"]
    valid = np.isfinite(r) & (r >= lo) & (r <= hi)
    out = r.copy()
    if cfg["layers.range_bias"]:
        out = out * (1 + device.scale) + device.offset
    if cfg["layers.fixed_pattern"]:
        out = out + device.zone_offset
    if cfg["layers.thermal"]:
        out = out + cfg["sensor.thermal_m_per_c"] * cfg["sensor.thermal_delta_c"]
    if cfg["layers.noise"]:
        out = out + rng.normal(size=r.shape) * noise_std(cfg, r)
    if cfg["layers.outliers"]:
        hit = rng.random(r.shape) < cfg["sensor.outlier_prob"]
        out = np.where(hit, rng.uniform(lo, hi, r.shape), out)
    if cfg["layers.dropouts"]:
        far = cfg["sensor.dropout_far_start"]
        p_far = np.clip((r / hi - far) / (1 - far), 0, 1)
        inc = np.degrees(np.arccos(np.clip(cos_inc, 0, 1)))
        p_graze = np.clip((inc - cfg["sensor.grazing_deg"]) / (90 - cfg["sensor.grazing_deg"]), 0, 1)
        p = 1 - (1 - cfg["sensor.dropout_base"]) * (1 - p_far) * (1 - p_graze)
        valid &= rng.random(r.shape) >= p
    return np.where(valid, out, np.nan), span > cfg["sensor.mixed_span_m"]
