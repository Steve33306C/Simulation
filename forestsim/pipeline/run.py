"""The complete measuring pipeline: DeviceOutput in, list of measured trees out."""
from dataclasses import dataclass

import numpy as np

from ..device import DeviceOutput
from .detect import arc_coverage, trunk_candidates
from .fit import fully_on_trunk, outline_dbh, robust_circle, smooth_outline, undo_footprint
from .preprocess import select_zones, to_world
from .register import register


@dataclass
class MeasuredTree:
    """What the app would report for one tree."""
    x: float                # position in the phone's own map (m)
    y: float
    dbh_a: float            # estimator A: circle diameter (m)
    dbh_b: float            # estimator B: from cross-section area (m)
    dbh: float              # headline: B when enough of the trunk was seen, otherwise A
    low_coverage: bool      # True when the headline had to fall back to A
    arc_deg: float
    points: int             # points in the slice
    mean_range: float       # mean scanning distance of those points (m)


@dataclass
class MapPoints:
    """Usable points in the phone's map, after alignment."""
    xyz: np.ndarray
    eye: np.ndarray         # sensor position (x, y) for each point
    dist: np.ndarray        # measured range (m)
    frame: np.ndarray

    def pick(self, mask):
        return MapPoints(self.xyz[mask], self.eye[mask], self.dist[mask], self.frame[mask])


def map_points(cfg, out):
    """Stages 1-3: choose zones, convert to points and align."""
    if not isinstance(out, DeviceOutput):
        raise TypeError("The pipeline accepts only a DeviceOutput")
    align = cfg["pipeline.registration"]
    near = cfg["pipeline.max_fit_range_m"]
    reach = max(near, cfg["pipeline.align_max_range_m"]) if align else near
    pts, f, z = to_world(cfg, out.frames, select_zones(cfg, out.frames, reach), out.rot, out.pos)
    found = MapPoints(pts, out.pos[f, :2], out.frames.range[f, z], f)
    # A later version can insert a point filter here, for example to remove people.
    fix = register(cfg, out, pts, f, found.dist) if align else None
    found = found.pick(found.dist <= near)
    if fix:
        path, state = fix
        found.xyz = np.column_stack([path.correct(state, found.xyz[:, :2], found.frame), found.xyz[:, 2]])
        found.eye = found.eye + path.at(state, found.frame)[0]
    return found


def measure_trees(cfg, out):
    """Detect and measure every tree in one walk."""
    pts = map_points(cfg, out)
    z = pts.xyz[:, 2]
    pts = pts.pick((z >= cfg["pipeline.detect_z_min_m"]) & (z <= cfg["pipeline.detect_z_max_m"]))
    in_slice = abs(pts.xyz[:, 2] - cfg["trunk.breast_height_m"]) <= cfg["metrics.slice_half_height_m"]
    trees = []
    for _, _, mine in trunk_candidates(cfg, pts.xyz[:, :2]):
        own = pts.pick(mine & in_slice)
        if len(own.xyz) < cfg["pipeline.slice_min_points"]:
            continue
        xy = own.xyz[:, :2]
        centre, radius, _ = robust_circle(cfg, xy)
        own = own.pick(fully_on_trunk(cfg, xy, own.eye, own.dist, centre, radius))
        if len(own.xyz) < cfg["pipeline.slice_min_points"]:
            continue
        xy = undo_footprint(cfg, own.xyz[:, :2], own.eye, own.dist, centre, radius)
        centre, radius, _ = robust_circle(cfg, xy)
        a, b = 2 * radius, outline_dbh(smooth_outline(cfg, xy, centre, radius))
        arc = arc_coverage(cfg, xy, centre)
        low = arc < cfg["pipeline.min_arc_deg"]
        trees.append(MeasuredTree(*map(float, centre), a, b, a if low else b, bool(low), arc, len(xy), float(own.dist.mean())))
    return trees
