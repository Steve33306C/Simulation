"""VL53L9CX model: sub-rays, on-chip mixing rule and switchable error layers (plan 4.3).

The output is what the chip reports per zone. Deciding which zones to trust, and converting ranges to
points, is the pipeline's job.
"""
from dataclasses import dataclass

import numpy as np

from .device import SensorFrames
from .geometry import grid_directions, noise_std

RULES = ("first_peak", "mean", "strongest_peak")


@dataclass
class CleanScan:
    """Error-free returns for every frame, (frames, zones)."""
    range: np.ndarray           # reported surface (m), nan = no return
    second_range: np.ndarray    # second surface (m), nan = none
    cos_inc: np.ndarray         # mean incidence cosine on the reported surface
    fraction: np.ndarray        # share of sub-rays that hit the reported surface


def subray_directions(cfg, device=None):
    """Sub-ray directions in the sensor frame, (zones, n*n, 3).

    With a device and the pointing layer on, these are where that sensor's zones really look: its field
    of view is slightly wider or narrower than nominal, and each zone is a little off its direction.
    """
    n, nv, nh = cfg["sensor.subrays"], cfg["sensor.zones_v"], cfg["sensor.zones_h"]
    d = grid_directions(cfg, n).reshape(nv, n, nh, n, 3).transpose(0, 2, 1, 3, 4).reshape(nv * nh, n * n, 3)
    if device is None or not cfg["layers.pointing"]:
        return d
    a = np.arctan(d[..., 0] / d[..., 2]) * (1 + device.fov_scale) + device.zone_tilt[:, None, 0]
    b = np.arctan(d[..., 1] / d[..., 2]) * (1 + device.fov_scale) + device.zone_tilt[:, None, 1]
    d = np.stack([np.tan(a), np.tan(b), np.ones_like(a)], -1)
    return d / np.linalg.norm(d, axis=-1, keepdims=True)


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
    fov_scale: float = 0.0              # field of view is this share wider than nominal
    zone_tilt: np.ndarray = None        # direction error of each zone (rad), (zones, 2)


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
    return Device(fixed, float(b * shrink), float(s * shrink), float(rng.uniform(-1, 1) * cfg["sensor.fov_scale_max"]),
                  rng.normal(0, np.radians(cfg["sensor.pointing_std_deg"]), (zones, 2)))


def measure(cfg, rng, device, scan):
    """Turn a clean scan into sensor output. Each error layer can be switched off.

    Both returns get the same fixed errors and separate random noise. Every layer has its own random
    stream, so switching one off leaves the others unchanged.
    """
    lo, hi = cfg["sensor.range_min_m"], cfg["sensor.range_max_m"]
    noise_a, noise_b, outlier, drop_a, drop_b = rng.spawn(5)
    shape, zones = scan.range.shape, scan.range.shape[1]

    def with_errors(r, at, stream):
        out = r.astype(np.float64)
        if cfg["layers.range_bias"]:
            out = out * (1 + device.scale) + device.offset
        out = out * (1 + cfg["sensor.extra_scale"]) + cfg["sensor.extra_offset_m"]
        if cfg["layers.fixed_pattern"]:
            out = out + device.zone_offset[at % zones]
        if cfg["layers.thermal"]:
            out = out + cfg["sensor.thermal_m_per_c"] * cfg["sensor.thermal_delta_c"]
        if cfg["layers.noise"]:
            out = out + stream.standard_normal(len(r)) * noise_std(cfg, r)
        return out

    def kept(r, graze, stream):
        far = cfg["sensor.dropout_far_start"]
        p_far = np.clip((r / hi - far) / (1 - far), 0, 1)
        return stream.random(len(r)) < (1 - cfg["sensor.dropout_base"]) * (1 - p_far) * (1 - graze)

    # Only zones with a return need any work.
    r = scan.range.ravel()
    at = np.flatnonzero((r >= lo) & (r <= hi))
    r = r[at]
    first = with_errors(r, at, noise_a)
    if cfg["layers.outliers"]:
        first = np.where(outlier.random(len(r)) < cfg["sensor.outlier_prob"], outlier.uniform(lo, hi, len(r)), first)
    cos = scan.cos_inc.ravel()[at]
    ok = np.ones(len(r), bool)
    if cfg["layers.dropouts"]:
        inc = np.degrees(np.arccos(np.clip(cos, 0, 1)))
        ok = kept(r, np.clip((inc - cfg["sensor.grazing_deg"]) / (90 - cfg["sensor.grazing_deg"]), 0, 1), drop_a)
    out = SensorFrames(np.full(shape, np.nan, np.float32), np.zeros(shape, np.float32), np.zeros(shape, bool),
                       np.full(shape, np.nan, np.float32))
    out.range.ravel()[at[ok]] = first[ok]
    out.signal.ravel()[at[ok]] = (scan.fraction.ravel()[at] * cos)[ok]

    at = at[ok]
    r2 = scan.second_range.ravel()[at]
    at, r2 = at[np.isfinite(r2)], r2[np.isfinite(r2)]
    second = with_errors(r2, at, noise_b)
    if cfg["layers.dropouts"]:
        ok = kept(r2, 0.0, drop_b)
        at, second = at[ok], second[ok]
    out.has_second.ravel()[at] = True
    out.second_range.ravel()[at] = second
    return out
