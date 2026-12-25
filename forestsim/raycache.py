"""Ray-cast a plot once and cache the clean zone returns (plan 4.6).

The cached values depend only on geometry, so noise and pose trials can reuse them. Hit IDs are
ground truth: they are kept in a separate file that only metrics may open.
"""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import numpy as np
import open3d as o3d

from .config import ROOT
from .sensor import RULES, combine_subrays, subray_directions

VERSION = 1             # raise when the geometry code changes, so old caches are not reused
KEYS = ["run.seed", "plot", "trunk", "trajectory", "sensor.zones_h", "sensor.zones_v", "sensor.fov_h_deg",
        "sensor.fov_v_deg", "sensor.frame_rate_hz", "sensor.subrays", "sensor.cluster_gap_m",
        "sensor.first_peak_min_weight", "sensor.range_max_m", "cache.range_unit_m"]
SPAN_MAX = 65535        # uint16 code for "part of the zone hit nothing or something very far away"


@dataclass
class CleanScan:
    """Error-free zone returns for every frame, (frames, zones)."""
    ranges: np.ndarray      # (3, frames, zones) in RULES order, metres, nan = no return
    span: np.ndarray        # metres, inf = open edge
    cos_inc: np.ndarray

    def by_rule(self, rule):
        return self.ranges[RULES.index(rule)]


def make_scene(trees, ground_half_size=200.0):
    """Ray-casting scene; tree i has geometry ID i and the flat ground comes last."""
    scene = o3d.t.geometry.RaycastingScene()
    for tr in trees:
        scene.add_triangles(o3d.core.Tensor(tr.vertices.astype(np.float32)), o3d.core.Tensor(tr.triangles.astype(np.uint32)))
    g = ground_half_size
    quad = np.array([[-g, -g, 0], [g, -g, 0], [g, g, 0], [-g, g, 0]], np.float32)
    scene.add_triangles(o3d.core.Tensor(quad), o3d.core.Tensor(np.array([[0, 1, 2], [0, 2, 3]], np.uint32)))
    return scene


def cast(cfg, scene, rot, pos):
    """Ray-cast frames and combine sub-rays. Returns the dict of ``combine_subrays``, zones flattened."""
    d = subray_directions(cfg)
    zones, m = d.shape[:2]
    world = np.einsum("fij,zmj->fzmi", rot, d).astype(np.float32)
    origin = np.broadcast_to(pos[:, None, None, :].astype(np.float32), world.shape)
    ans = scene.cast_rays(o3d.core.Tensor(np.concatenate([origin, world], -1)))
    cos = np.abs(np.einsum("fzmi,fzmi->fzm", ans["primitive_normals"].numpy(), world))
    return combine_subrays(ans["t_hit"].numpy().reshape(-1, m), cos.reshape(-1, m),
                           ans["geometry_ids"].numpy().astype(np.int64).reshape(-1, m),
                           cfg["sensor.cluster_gap_m"], cfg["sensor.first_peak_min_weight"], cfg["sensor.range_max_m"])


def _paths(cfg, index):
    stem = f"v{VERSION}_{cfg.digest(KEYS)}_{index}"
    return ROOT / "cache" / f"scan_{stem}.npz", ROOT / "cache" / f"truth_{stem}.npz"


def clean_scan(cfg, index, trees, traj):
    """Clean scan for a plot, from the cache when available."""
    path, truth_path = _paths(cfg, index)
    unit = cfg["cache.range_unit_m"]
    if not (path.exists() and truth_path.exists()):
        scene, step = make_scene(trees), cfg["cache.chunk_frames"]

        def chunk(a):
            c = cast(cfg, scene, traj.rot[a:a + step], traj.pos[a:a + step])
            f = len(traj.t[a:a + step])
            code = np.nan_to_num(np.round(c["ranges"] / unit), nan=0)
            return (np.where(code > SPAN_MAX, 0, code).astype(np.uint16).reshape(3, f, -1),
                          np.minimum(np.nan_to_num(c["span"] / unit, nan=SPAN_MAX, posinf=SPAN_MAX), SPAN_MAX).astype(np.uint16).reshape(f, -1),
                          np.round(np.nan_to_num(c["cos"]) * 255).astype(np.uint8).reshape(f, -1),
                          c["hit_id"].astype(np.int16).reshape(f, -1))

        with ThreadPoolExecutor(cfg["cache.threads"]) as pool:
            parts = list(pool.map(chunk, range(0, len(traj.t), step)))
        r, s, c, h = (np.concatenate(p, axis=1 if i == 0 else 0) for i, p in enumerate(zip(*parts)))
        path.parent.mkdir(exist_ok=True)
        np.savez(truth_path, hit_id=h)
        np.savez(path, ranges=r, span=s, cos=c)
    with np.load(path) as f:
        r, s, c = f["ranges"], f["span"], f["cos"]
    return CleanScan(np.where(r == 0, np.nan, r * np.float32(unit)),
                     np.where(s == SPAN_MAX, np.inf, s * np.float32(unit)), c / np.float32(255))


def true_hit_ids(cfg, index):
    """Ground-truth surface ID per zone. For metrics and checks only, never for the pipeline."""
    with np.load(_paths(cfg, index)[1]) as f:
        return f["hit_id"]
