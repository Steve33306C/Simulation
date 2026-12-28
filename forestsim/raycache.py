"""Ray-cast a plot once and cache the clean zone returns (plan 4.6).

The cached values depend only on geometry, so noise and pose trials can reuse them. Hit IDs are
ground truth: they are kept in a separate file that only metrics may open.
"""
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import open3d as o3d

from .config import ROOT
from .sensor import CleanScan, combine_subrays, subray_directions

VERSION = 3             # raise when the geometry code changes, so old caches are not reused
KEYS = ["run.seed", "plot", "trunk", "trajectory", "sensor.zones_h", "sensor.zones_v", "sensor.fov_h_deg",
        "sensor.fov_v_deg", "sensor.frame_rate_hz", "sensor.subrays", "sensor.range_rule", "sensor.cluster_gap_m",
        "sensor.first_peak_min_weight", "sensor.range_max_m", "cache.range_unit_m"]
COS_STEPS = 255         # incidence cosine is stored in one byte


class Scene(o3d.t.geometry.RaycastingScene):
    """Ray-casting scene that remembers where its trunks stand, as (x, y, radius) columns."""
    columns = None


def _column(ob):
    """Upright column that contains the whole object."""
    xy = (ob[0] if isinstance(ob, tuple) else ob.vertices)[:, :2]
    centre = (xy.min(0) + xy.max(0)) / 2
    return [*centre, np.hypot(*(xy - centre).T).max()]


def make_scene(objects, ground=True, ground_half_size=200.0):
    """Ray-casting scene; object i has geometry ID i and the flat ground comes last.

    Objects are trees or plain ``(vertices, triangles)`` pairs.
    """
    scene = Scene()
    if ground:
        scene.columns = np.array([_column(ob) for ob in objects])
    for ob in objects:
        v, f = ob if isinstance(ob, tuple) else (ob.vertices, ob.triangles)
        scene.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(f.astype(np.uint32)))
    if not ground:
        return scene
    g = ground_half_size
    quad = np.array([[-g, -g, 0], [g, -g, 0], [g, g, 0], [-g, g, 0]], np.float32)
    scene.add_triangles(o3d.core.Tensor(quad), o3d.core.Tensor(np.array([[0, 1, 2], [0, 2, 3]], np.uint32)))
    return scene


def cast(cfg, scene, rot, pos, directions=None):
    """Ray-cast frames and combine sub-rays. Returns the dict of ``combine_subrays``, zones flattened."""
    d = subray_directions(cfg) if directions is None else directions
    zones, m = d.shape[:2]
    world = np.matmul(d.reshape(1, -1, 3), rot.transpose(0, 2, 1)).astype(np.float32).reshape(-1, m, 3)
    origin = np.repeat(pos.astype(np.float32), zones, 0)[:, None, :]
    if getattr(scene, "columns", None) is None:
        depth, cos, ids = _trace(scene, origin, world)
    else:
        # Zones that point away from every trunk see only flat ground or nothing, which needs no search.
        near = _towards_trunks(cfg, scene.columns, pos, world[:, m // 2].reshape(len(pos), zones, 3)).ravel()
        down = world[..., 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            depth = np.where(down < 0, -origin[..., 2] / down, np.float32(np.inf))
        cos, ids = np.abs(down), np.full(depth.shape, len(scene.columns), np.int64)
        if near.any():
            depth[near], cos[near], ids[near] = _trace(scene, origin[near], world[near])
    return combine_subrays(depth, cos, ids, cfg["sensor.range_rule"], cfg["sensor.cluster_gap_m"],
                           cfg["sensor.first_peak_min_weight"], cfg["sensor.range_max_m"])


def _trace(scene, origin, world):
    rays = np.concatenate([np.broadcast_to(origin, world.shape), world], -1)
    ans = scene.cast_rays(o3d.core.Tensor(rays))
    return (ans["t_hit"].numpy(), np.abs(np.einsum("zmi,zmi->zm", ans["primitive_normals"].numpy(), world)),
            ans["geometry_ids"].numpy().astype(np.int64))


def _towards_trunks(cfg, columns, pos, look):
    """Zones (frames, zones) whose direction, seen from above, comes near a trunk within range."""
    rel = columns[None, :, :2] - pos[:, None, :2]
    dist = np.hypot(*rel.transpose(2, 0, 1))
    half = np.arcsin(np.clip(columns[:, 2] / np.maximum(dist, 1e-6), 0, 1))
    pitch = np.radians(max(cfg["sensor.fov_h_deg"] / cfg["sensor.zones_h"], cfg["sensor.fov_v_deg"] / cfg["sensor.zones_v"]))
    flat = np.hypot(look[..., 0], look[..., 1])
    margin = 2 * pitch / np.maximum(flat, 0.1)          # twice a zone, wider where the sensor looks up or down
    heading, out = np.arctan2(look[..., 1], look[..., 0]), np.zeros(look.shape[:2], bool)
    for t in range(len(columns)):
        f = np.flatnonzero(dist[:, t] <= cfg["sensor.range_max_m"] + columns[t, 2])
        off = heading[f] - np.arctan2(rel[f, t, 1], rel[f, t, 0])[:, None]
        out[f] |= np.abs((off + np.pi) % (2 * np.pi) - np.pi) <= half[f, t][:, None] + margin[f]
    return out


def _paths(cfg, index):
    stem = f"v{VERSION}_{cfg.digest(KEYS)}_{index}"
    return ROOT / "cache" / f"scan_{stem}.npz", ROOT / "cache" / f"truth_{stem}.npz"


def _cast_packed(cfg, objects, traj, ground=True, directions=None):
    """Ray-cast a whole walk in parallel and pack the results into small integers."""
    unit, rays = cfg["cache.range_unit_m"], cfg["sensor.subrays"] ** 2
    scene, step = make_scene(objects, ground), cfg["cache.chunk_frames"]

    def chunk(a):
        c = cast(cfg, scene, traj.rot[a:a + step], traj.pos[a:a + step], directions)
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


def cast_scan(cfg, objects, traj, ground=True, directions=None):
    """Clean scan without the cache. Returns ``(CleanScan, hit IDs)``."""
    data = _cast_packed(cfg, objects, traj, ground, directions)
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
