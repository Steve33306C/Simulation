"""Bench calibration: scan pipes of known size at known distances and fit range offset and scale (plan 4.5)."""
from dataclasses import dataclass, replace

import numpy as np

from .geometry import grid_directions
from .plot_gen import make_pipe
from .raycache import cast_scan
from .sensor import CleanScan, measure, subray_directions
from .trajectory import Trajectory, look_rotation


@dataclass
class Calibration:
    """Fitted model: measured = true * (1 + scale) + offset."""
    offset: float = 0.0
    scale: float = 0.0


def expected_ranges(cfg, distance, radius):
    """Mean range from each zone to an upright pipe, or nan where the zone is not fully on the pipe.

    Averages over the zone's footprint, because a zone is wide enough for the pipe's curve to matter.
    """
    n, nv, nh = cfg["calibration.footprint_samples"], cfg["sensor.zones_v"], cfg["sensor.zones_h"]
    d = grid_directions(cfg, n)
    flat = d[..., 0] ** 2 + d[..., 2] ** 2
    along = d[..., 2] * distance
    disc = along ** 2 - flat * (distance ** 2 - radius ** 2)
    r = (along - np.sqrt(np.where(disc > 0, disc, np.nan))) / flat
    r = np.where(abs(r * d[..., 1]) < cfg["calibration.pipe_length_m"] / 2, r, np.nan)
    return r.reshape(nv, n, nh, n).mean(axis=(1, 3)).ravel()


def bench_scan(cfg, distance, radius, device=None):
    """Clean scan of one pipe standing upright in front of a level sensor (one frame)."""
    h = cfg["calibration.pipe_length_m"]
    pose = Trajectory(np.zeros(1), look_rotation(np.zeros(1)), np.array([[0, 0, h / 2]]), np.zeros(1, int), 0.0)
    return cast_scan(cfg, [make_pipe(radius, h, distance, 0.0, cfg["trunk.segments"])], pose, ground=False,
                     directions=subray_directions(cfg, device))[0]


def calibrate(cfg, rng, device):
    """Run the bench calibration for one sensor and return the fitted offset and scale.

    The bench is at the calibration temperature, so the thermal layer is off here.
    """
    bench = cfg.override({"layers.thermal": False})
    expect, measured = [], []
    for diameter in cfg["calibration.pipe_diameters_m"]:
        for distance in cfg["calibration.distances_m"]:
            placed = distance + rng.normal(0, cfg["calibration.placement_std_m"])
            one = bench_scan(cfg, placed, diameter / 2, device)
            many = CleanScan(*(np.repeat(getattr(one, k), cfg["calibration.frames"], 0)
                               for k in ("range", "second_range", "cos_inc", "fraction")))
            got = measure(bench, rng, device, many)
            r = np.where((got.signal >= cfg["pipeline.min_signal"]) & ~got.has_second, got.range, np.nan)
            e = expected_ranges(cfg, distance, diameter / 2)
            use = np.isfinite(e) & (np.isfinite(r).mean(0) > 0.5)
            expect.append(e[use])
            measured.append(np.nanmedian(r[:, use], axis=0))        # the median ignores random returns
    e, m = np.concatenate(expect), np.concatenate(measured)
    scale, offset = np.polyfit(e, m - e, 1)
    return Calibration(float(offset), float(scale))


def apply_calibration(frames, cal):
    """Correct measured ranges with a fitted calibration."""
    def fix(r):
        return (r - cal.offset) / (1 + cal.scale)
    return replace(frames, range=fix(frames.range), second_range=fix(frames.second_range))
