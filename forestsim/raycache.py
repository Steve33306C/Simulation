"""Ray-cast a plot once and cache the clean zone returns (plan 4.6).

The cached values depend only on geometry, so noise and pose trials can reuse them. Hit IDs are
ground truth: they are kept in a separate file that only metrics may open.
"""
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import open3d as o3d

from .config import ROOT
from .sensor import CleanScan, combine_subrays, subray_directions

VERSION = 2             # raise when the geometry code changes, so old caches are not reused
KEYS = ["run.seed", "plot", "trunk", "trajectory", "sensor.zones_h", "sensor.zones_v", "sensor.fov_h_deg",
        "sensor.fov_v_deg", "sensor.frame_rate_hz", "sensor.subrays", "sensor.range_rule", "sensor.cluster_gap_m",
        "sensor.first_peak_min_weight", "sensor.range_max_m", "cache.range_unit_m"]
COS_STEPS = 255         # incidence cosine is stored in one byte


def make_scene(objects, ground=True, ground_half_size=200.0):
    """Ray-casting scene; object i has geometry ID i and the flat ground comes last.

    Objects are trees or plain ``(vertices, triangles)`` pairs.
    """
    scene = o3d.t.geometry.RaycastingScene()
    for ob in objects:
        v, f = ob if isinstance(ob, tuple) else (ob.vertices, ob.triangles)
        scene.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(f.astype(np.uint32)))
    if not ground:
        return scene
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
                           cfg["sensor.range_rule"], cfg["sensor.cluster_gap_m"], cfg["sensor.first_peak_min_weight"],
                           cfg["sensor.range_max_m"])


def _paths(cfg, index):
    stem = f"v{VERSION}_{cfg.digest(KEYS)}_{index}"
    return ROOT / "cache" / f"scan_{stem}.npz", ROOT / "cache" / f"truth_{stem}.npz"


def _cast_packed(cfg, objects, traj, ground=True):
    """Ray-cast a whole walk in parallel and pack the results into small integers."""
    unit, rays = cfg["cache.range_unit_m"], cfg["sensor.subrays"] ** 2
    scene, step = make_scene(objects, ground), cfg["cache.chunk_frames"]

    def chunk(a):
        c = cast(cfg, scene, traj.rot[a:a + step], traj.pos[a:a + step])
        f = len(traj.t[a:a + step])
        packed = {"range": np.nan_to_num(np.round(c["range"] / unit)).astype(np.uint16),
                  "second_range": np.nan_to_num(np.round(c["second_range"] / unit)).astype(np.uint16),
                  "cos": np.round(c["cos"] * COS_STEPS).astype(np.uint8),
                  "hits": np.round(c["fraction"] * rays).astype(np.uint8),
                  "hit_id": c["hit_id"].astype(np.int16)}
        return {k: v.reshape(f, -1) for k, v in packed.items()}

    with ThreadPoolExecutor(cfg["cache.threads"]) as pool:
        parts = list(pool.map(chunk, range(0, len(traj.t), step)))
    return {k: np.concatenate([q[k] for q in parts]) for k in parts[0]}


def _unpack(cfg, data):
    unit, rays = np.float32(cfg["cache.range_unit_m"]), np.float32(cfg["sensor.subrays"] ** 2)
    r, r2 = data["range"], data["second_range"]
    return CleanScan(np.where(r == 0, np.nan, r * unit), np.where(r2 == 0, np.nan, r2 * unit),
                     data["cos"] / np.float32(COS_STEPS), data["hits"] / rays)


def cast_scan(cfg, objects, traj, ground=True):
    """Clean scan without the cache, for small scenes. Returns ``(CleanScan, hit IDs)``."""
    data = _cast_packed(cfg, objects, traj, ground)
    return _unpack(cfg, data), data["hit_id"]


def clean_scan(cfg, index, trees, traj):
    """Clean scan for a plot under the configured mixing rule, from the cache when available."""
    path, truth_path = _paths(cfg, index)
    if not (path.exists() and truth_path.exists()):
        data = _cast_packed(cfg, trees, traj)
        path.parent.mkdir(exist_ok=True)
        np.savez(truth_path, hit_id=data.pop("hit_id"))
        np.savez(path, **data)
    with np.load(path) as f:
        return _unpack(cfg, f)


def true_hit_ids(cfg, index):
    """Ground-truth surface ID per zone. For metrics and checks only, never for the pipeline."""
    with np.load(_paths(cfg, index)[1]) as f:
        return f["hit_id"]
