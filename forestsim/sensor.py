"""VL53L9CX model: sub-rays, on-chip mixing rule and switchable error layers (plan 4.3).

The output is what the chip reports per zone. Deciding which zones to trust, and converting ranges to
points, is the pipeline's job.
"""
from dataclasses import dataclass

import numpy as np

from .geometry import grid_directions

RULES = ("first_peak", "mean", "strongest_peak")


@dataclass
class CleanScan:
    """Error-free returns for every frame, (frames, zones)."""
    range: np.ndarray           # reported surface (m), nan = no return
    second_range: np.ndarray    # second surface (m), nan = none
    cos_inc: np.ndarray         # mean incidence cosine on the reported surface
    fraction: np.ndarray        # share of sub-rays that hit the reported surface


@dataclass
class SensorFrames:
    """What the chip outputs, (frames, zones)."""
    range: np.ndarray           # measured range (m), nan = no return
    signal: np.ndarray          # signal-strength proxy, 0 to 1
    has_second: np.ndarray      # True when a second surface was reported
    second_range: np.ndarray    # its measured range (m), nan = none


def subray_directions(cfg):
    """Sub-ray directions in the sensor frame, (zones, n*n, 3)."""
    n, nv, nh = cfg["sensor.subrays"], cfg["sensor.zones_v"], cfg["sensor.zones_h"]
    d = grid_directions(cfg, n).reshape(nv, n, nh, n, 3)
    return d.transpose(0, 2, 1, 3, 4).reshape(nv * nh, n * n, 3)


def combine_subrays(depth, cos_inc, hit_id, rule, gap, min_weight, max_range=np.inf):
    """Merge the sub-rays of each zone, (zones, m), into the returns the chip would report.

    Sub-rays that miss (``inf``) or hit beyond ``max_range`` return no light. Returns a dict with
    ``range``, ``second_range``, ``cos``, ``fraction`` and ``hit_id``. Same result as
    ``combine_full``, but a zone that sees one surface only needs a plain mean, not sorting.
    """
    z, m = depth.shape
    depth = np.where(depth > max_range, np.inf, depth)
    near, far = depth.min(1), depth.max(1)
    simple = np.isfinite(far) & (far <= near + gap)
    rest = np.isfinite(near) & ~simple
    out = {"range": np.full(z, np.nan), "second_range": np.full(z, np.nan), "cos": np.zeros(z),
           "fraction": np.zeros(z), "hit_id": np.full(z, -1, np.int64)}
    out["range"][simple] = depth[simple].mean(1, dtype=np.float64)
    out["cos"][simple] = cos_inc[simple].mean(1, dtype=np.float64)
    out["fraction"][simple] = 1.0
    out["hit_id"][simple] = hit_id[simple, depth[simple].argmin(1)]
    if rest.any():
        for k, v in combine_full(depth[rest], cos_inc[rest], hit_id[rest], rule, gap, min_weight).items():
            out[k][rest] = v
    return out


def combine_full(depth, cos_inc, hit_id, rule, gap, min_weight):
    """Merge sub-rays by grouping sorted depths into surfaces separated by more than ``gap``.

    The ``mean`` rule stands for a chip that cannot tell surfaces apart, so it blends all hits and
    never reports a second return. The other rules report the strongest remaining surface as second
    return when it holds at least ``min_weight`` of the zone.
    """
    if rule not in RULES:
        raise ValueError(f"Unknown range rule {rule}")
    z, m = depth.shape
    order = np.argsort(depth, axis=1)
    d = np.take_along_axis(depth, order, 1)
    ok = np.isfinite(d)
    with np.errstate(invalid="ignore"):
        lab = np.concatenate([np.zeros((z, 1), int), np.cumsum(np.diff(d, axis=1) > gap, axis=1)], 1)
    if rule == "mean":
        lab[:] = 0
    flat = (lab + m * np.arange(z)[:, None]).ravel()

    def total(v):
        return np.bincount(flat, v.ravel(), z * m).reshape(z, m)

    weight, dsum = total(ok.astype(float)), total(np.where(ok, d, 0))
    csum = total(np.where(ok, np.take_along_axis(cos_inc, order, 1), 0))
    row, chosen, big = np.arange(z), weight.argmax(1), weight >= min_weight * m
    if rule == "first_peak":
        chosen = np.where(big.any(1), big.argmax(1), chosen)
    w = weight[row, chosen]
    left = weight.copy()
    left[row, chosen] = 0
    other = left.argmax(1)
    with np.errstate(invalid="ignore", divide="ignore"):
        rng = dsum[row, chosen] / w
        cos = np.where(w > 0, csum[row, chosen] / w, 0)
        second = np.where(left[row, other] >= min_weight * m, dsum[row, other] / left[row, other], np.nan)
    ids = np.take_along_axis(hit_id, order, 1)[row, (lab == chosen[:, None]).argmax(1)]
    return {"range": rng, "second_range": second, "cos": cos, "fraction": w / m, "hit_id": np.where(w > 0, ids, -1)}


@dataclass
class Device:
    """Fixed errors of one physical sensor, drawn once."""
    zone_offset: np.ndarray
    offset: float
    scale: float


def bias_limit(cfg, r):
    """Largest total range error the datasheet allows at range ``r`` (Table 27)."""
    return np.where(r < cfg["sensor.bias_split_m"], cfg["sensor.offset_max_m"], cfg["sensor.scale_max"] * r)


def draw_device(cfg, rng):
    """Draw one uncalibrated sensor whose offset and scale together stay within the datasheet limit."""
    zones = cfg["sensor.zones_h"] * cfg["sensor.zones_v"]
    fixed = rng.normal(0, cfg["sensor.zone_offset_std_m"], zones)
    b, s = rng.uniform(-1, 1, 2) * [cfg["sensor.offset_max_m"], cfg["sensor.scale_max"]]
    # The error is a straight line in r, so it can only exceed the limit first at these ranges.
    r = np.array([cfg["sensor.bias_range_min_m"], cfg["sensor.bias_split_m"], cfg["sensor.bias_range_max_m"]])
    shrink = min(1.0, float((bias_limit(cfg, r) / np.maximum(abs(b + s * r), np.finfo(float).tiny)).min()))
    return Device(fixed, float(b * shrink), float(s * shrink))


def noise_std(cfg, r):
    """Temporal noise std (m) at range ``r``, scaled for exposure (D5)."""
    base = np.where(r < cfg["sensor.noise_split_m"], cfg["sensor.noise_short_m"], cfg["sensor.noise_long_frac"] * r)
    return base * (cfg["sensor.exposure_ref_ms"] / cfg["sensor.exposure_ms"]) ** cfg["sensor.exposure_exponent"]


def measure(cfg, rng, device, scan):
    """Turn a clean scan into sensor output. Each error layer can be switched off.

    Both returns get the same fixed errors and separate random noise.
    """
    lo, hi = cfg["sensor.range_min_m"], cfg["sensor.range_max_m"]

    def with_errors(r):
        out = r.astype(np.float64)
        if cfg["layers.range_bias"]:
            out = out * (1 + device.scale) + device.offset
        if cfg["layers.fixed_pattern"]:
            out = out + device.zone_offset
        if cfg["layers.thermal"]:
            out = out + cfg["sensor.thermal_m_per_c"] * cfg["sensor.thermal_delta_c"]
        if cfg["layers.noise"]:
            out = out + rng.normal(size=r.shape) * noise_std(cfg, r)
        return out

    def dropped(r, graze):
        far = cfg["sensor.dropout_far_start"]
        p_far = np.clip((r / hi - far) / (1 - far), 0, 1)
        return rng.random(r.shape) >= (1 - cfg["sensor.dropout_base"]) * (1 - p_far) * (1 - graze)

    first, second = with_errors(scan.range), with_errors(scan.second_range)
    valid = np.isfinite(scan.range) & (scan.range >= lo) & (scan.range <= hi)
    if cfg["layers.outliers"]:
        hit = rng.random(first.shape) < cfg["sensor.outlier_prob"]
        first = np.where(hit, rng.uniform(lo, hi, first.shape), first)
    valid_second = np.isfinite(second)
    if cfg["layers.dropouts"]:
        inc = np.degrees(np.arccos(np.clip(scan.cos_inc, 0, 1)))
        graze = np.clip((inc - cfg["sensor.grazing_deg"]) / (90 - cfg["sensor.grazing_deg"]), 0, 1)
        valid &= ~dropped(scan.range, graze)
        valid_second &= ~dropped(scan.second_range, 0.0)
    valid_second &= valid
    return SensorFrames(np.where(valid, first, np.nan), np.where(valid, scan.fraction * scan.cos_inc, 0.0),
                        valid_second, np.where(valid_second, second, np.nan))
