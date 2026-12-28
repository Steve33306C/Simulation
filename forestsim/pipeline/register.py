"""Align views of the same trunks from different times and passes.

The phone's pose drifts by up to about a metre and a few degrees between passes. This stage finds a
smooth correction along the walk: a shift (dx, dy) and a turn at regular steps of distance, plus one gyro
scale error for the whole walk.

1. Coarse: trunk centres found in short pieces of the walk act as landmarks. Each piece is matched to
   the map built so far, and the correction is solved so that repeated sightings agree.
2. Fine: point-to-surface ICP. All trunks are used at once; each is a leaning, tapering outline that is
   solved together with the correction, so the map is not frozen around early mistakes.
"""
from dataclasses import dataclass

import numpy as np
from scipy import linalg
from scipy.spatial import cKDTree

from .detect import trunk_candidates
from ..geometry import noise_std
from .fit import footprint_shift, shape_prior, spread_of, tukey, zone_width


def perp(v):
    """Vectors turned by +90 degrees."""
    return np.stack([-v[..., 1], v[..., 0]], -1)


def turn(v, angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.stack([c * v[..., 0] - s * v[..., 1], s * v[..., 0] + c * v[..., 1]], -1)


class Path:
    """Estimated walk with correction nodes every ``step`` metres.

    The state is one vector: dx, dy, angle for each node, then one gyro scale error for the whole walk,
    which adds an angle proportional to how far the phone has turned since the start.
    """

    def __init__(self, cfg, out, step):
        xy = out.pos[:, :2]
        self.xy = xy
        self.s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])
        self.n = max(int(np.ceil(self.s[-1] / step)), 2) + 1
        self.size = 3 * self.n + 1
        grid = np.linspace(0, self.s[-1], self.n)
        u = np.interp(self.s, grid, np.arange(self.n))
        self.k = np.minimum(u.astype(int), self.n - 2)
        self.w = u - self.k
        yaw = np.unwrap(np.arctan2(out.rot[:, 1, 2], out.rot[:, 0, 2]))
        self.yaw = yaw - yaw[0]
        turned = np.interp(grid, self.s, np.concatenate([[0], np.cumsum(abs(np.diff(yaw)))]))
        node_xy = np.stack([np.interp(grid, self.s, xy[:, i]) for i in range(2)], -1)
        node_yaw = np.interp(grid, self.s, self.yaw)
        self.move, self.move_yaw = np.diff(node_xy, axis=0), (node_yaw[1:] + node_yaw[:-1]) / 2
        step = grid[1]
        self.sd_shift = cfg["pipeline.drift_prior_frac"] * step
        self.sd_change = cfg["pipeline.drift_change_prior"] * step ** 1.5
        self.sd_turn = np.radians(cfg["pipeline.turn_prior_deg"]) + cfg["pipeline.turn_prior_frac"] * np.diff(turned)
        self.sd_scale = cfg["pipeline.gyro_scale_prior"]

    def at(self, state, f):
        """Shift and angle at frames ``f``."""
        nodes, w = state[:-1].reshape(-1, 3), self.w[f][:, None]
        c = nodes[self.k[f]] * (1 - w) + nodes[self.k[f] + 1] * w
        return c[:, :2], c[:, 2] + state[-1] * self.yaw[f]

    def correct(self, state, xy, f):
        """Apply the correction to world points seen in frames ``f``."""
        shift, angle = self.at(state, f)
        return self.xy[f] + shift + turn(xy - self.xy[f], angle)

    def resample(self, state, other):
        """The same correction expressed on the nodes of ``other``."""
        a, b = np.linspace(0, 1, self.n), np.linspace(0, 1, other.n)
        nodes = np.stack([np.interp(b, a, c) for c in state[:-1].reshape(-1, 3).T], -1)
        return np.append(nodes.ravel(), state[-1])

    def prior(self):
        """What is known about drift before looking at any tree, as least-squares rows.

        Drift is small and changes gradually along the walk, and the walk starts uncorrected. A wrong
        heading also bends the path after it, so part of the shift follows from the angle.
        """
        m, i, bend = self.n - 1, np.arange(self.n - 1), perp(self.move)
        shift, angle = np.zeros((2, m, self.size)), np.zeros((m, self.size))
        for c in range(2):
            shift[c, i, 3 * i + 3 + c], shift[c, i, 3 * i + c] = 1, -1
            shift[c, i, 3 * i + 2], shift[c, i, -1] = -bend[:, c], -bend[:, c] * self.move_yaw
        angle[i, 3 * i + 5], angle[i, 3 * i + 2] = 1, -1
        fixed = np.zeros((4, self.size))
        fixed[np.arange(3), np.arange(3)], fixed[3, -1] = 1e4, 1 / self.sd_scale
        return np.vstack([*shift / self.sd_shift, *np.diff(shift, axis=1) / self.sd_change,
                          angle / self.sd_turn[:, None], fixed])


@dataclass
class Sighting:
    """One trunk centre found in one short piece of the walk."""
    frame: int
    xy: np.ndarray
    radius: float
    tree: int = -1


def find_sightings(cfg, path, pts, f):
    """Trunk centres in each short piece of the walk, in order."""
    lo, hi = cfg["pipeline.detect_z_min_m"], cfg["pipeline.detect_z_max_m"]
    band = (pts[:, 2] >= lo) & (pts[:, 2] <= hi)
    xy, f = pts[band, :2], f[band]
    piece = (path.s[f] / cfg["pipeline.piece_m"]).astype(int)
    edges = np.searchsorted(piece, np.arange(piece[-1] + 2)) if len(piece) else [0]
    found = []
    for a, b in zip(edges[:-1], edges[1:]):
        for centre, radius, mine in trunk_candidates(cfg, xy[a:b]):
            found.append(Sighting(int(np.median(f[a:b][mine])), centre, radius))
    return sorted(found, key=lambda o: o.frame)


def solve_landmarks(cfg, path, prior_ata, seen, trees):
    """Least-squares correction and landmark positions from all matched sightings."""
    u = path.size
    ata = np.zeros((u + 2 * trees,) * 2)
    ata[:u, :u] = prior_ata
    atb = np.zeros(len(ata))
    f = np.array([o.frame for o in seen])
    obs = np.array([o.xy for o in seen])
    lever = perp(obs - path.xy[f])
    k, w, sd = path.k[f], path.w[f], cfg["pipeline.landmark_sd_m"]
    col = np.array([o.tree for o in seen]) * 2 + u
    for c in range(2):                      # obs + shift + angle * lever - landmark = 0
        idx = np.stack([3 * k + c, 3 * k + 2, 3 * k + 3 + c, 3 * k + 5, np.full(len(f), u - 1), col + c], 1)
        val = np.stack([1 - w, (1 - w) * lever[:, c], w, w * lever[:, c], path.yaw[f] * lever[:, c], -np.ones(len(f))], 1) / sd
        np.add.at(ata, (idx[:, :, None], idx[:, None, :]), val[:, :, None] * val[:, None, :])
        np.add.at(atb, idx, -val * obs[:, c:c + 1] / sd)
    x = solve_positive(ata, atb, u - 1)
    return x[:u], x[u:].reshape(-1, 2)


def coarse_align(cfg, path, seen):
    """Match sightings to a growing map of trunk centres. Returns ``(state, centres, radii)``."""
    gate = cfg["pipeline.match_gate_m"]
    prior = path.prior()
    ata = prior.T @ prior
    state, centres, i = np.zeros(path.size), np.zeros((0, 2)), 0
    while i < len(seen):
        j = i
        while j < len(seen) and path.s[seen[j].frame] - path.s[seen[i].frame] < cfg["pipeline.piece_m"]:
            j += 1
        for o in seen[i:j]:
            p = path.correct(state, o.xy[None], np.array([o.frame]))[0]
            gap = np.linalg.norm(centres - p, axis=1)
            if len(gap) and gap.min() < gate:
                o.tree = int(gap.argmin())
            else:
                o.tree = len(centres)
                centres = np.vstack([centres, p])
        state, centres = solve_landmarks(cfg, path, ata, seen[:j], len(centres))
        i = j
    radii = np.array([np.median([o.radius for o in seen if o.tree == t]) for t in range(len(centres))])
    return state, centres, radii


def harmonics(unit, highest):
    """cos(k theta) and sin(k theta) for k = 2..highest, from unit vectors (cos theta, sin theta)."""
    c, s = [unit[:, 0]], [unit[:, 1]]
    for _ in range(highest - 1):
        c.append(c[-1] * unit[:, 0] - s[-1] * unit[:, 1])
        s.append(s[-1] * unit[:, 0] + c[-2] * unit[:, 1])
    return np.stack(c[1:], -1), np.stack(s[1:], -1)


def normal_equations(val, res, node, tree, u, size, trees):
    """Sum J^T J and -J^T r. Rows with the same pair of nodes and the same tree fill the same block."""
    ata, rhs = np.zeros((u + size * trees,) * 2), np.zeros(u + size * trees)
    key = node * trees + tree
    order = np.argsort(key, kind="stable")
    val, res, key = val[order], res[order], key[order]
    edges = np.concatenate([[0], np.flatnonzero(np.diff(key)) + 1, [len(key)]])
    for a, b in zip(edges[:-1], edges[1:]):
        k, t = divmod(int(key[a]), trees)
        idx = np.concatenate([np.arange(3 * k, 3 * k + 6), [u - 1], np.arange(u + size * t, u + size * (t + 1))])
        block = val[a:b]
        ata[np.ix_(idx, idx)] += block.T @ block
        rhs[idx] -= res[a:b] @ block
    return ata, rhs


def solve_positive(ata, rhs, n):
    """Solve a symmetric positive definite system whose first ``n`` unknowns are the walk's nodes.

    Each node is tied only to the next two, so that part is a narrow band; the few other unknowns
    (gyro scale and trunks) are eliminated from it exactly. Much faster than a dense solution.
    """
    band = 8                                # three values per node, up to two nodes away
    ab = np.zeros((band + 1, n))
    for k in range(band + 1):
        ab[band - k, k:] = np.diagonal(ata[:n, :n], k)
    side = ata[:n, n:]
    y = linalg.solveh_banded(ab, np.column_stack([side, rhs[:n]]), check_finite=False)
    rest = linalg.cho_factor(ata[n:, n:] - side.T @ y[:, :-1], check_finite=False)
    x = linalg.cho_solve(rest, rhs[n:] - side.T @ y[:, -1], check_finite=False)
    return np.concatenate([y[:, -1] - y[:, :-1] @ x, x])


def fine_align(cfg, path, state, centres, radii, pts, f, dist):
    """ICP over all trunks at once, comparing measured with predicted distance along each ray.

    Returns the refined correction.
    """
    z, bh = pts[:, 2], cfg["trunk.breast_height_m"]
    band = np.flatnonzero((z >= cfg["pipeline.align_z_min_m"]) & (z <= cfg["pipeline.align_z_max_m"]))
    band = band[::max(len(band) // cfg["pipeline.align_max_points"], 1)]
    pts, f, dist, up = pts[band], f[band], dist[band], z[band] - bh
    pointing = np.radians(cfg["pipeline.pointing_sd_deg"])
    orders = np.arange(2, cfg["pipeline.outline_harmonics"] + 1)
    size = 6 + 2 * len(orders)              # centre 2, lean 2, radius, taper, outline harmonics
    model = np.zeros((len(centres), size))
    model[:, :2], model[:, 4] = centres, radii
    u = path.size
    prior = path.prior()
    prior_ata = prior.T @ prior
    sd_model = np.concatenate([[np.inf] * 2, [np.tan(np.radians(cfg["pipeline.lean_prior_deg"]))] * 2,
                               [np.inf, cfg["pipeline.taper_prior"]], shape_prior(cfg)])

    all_pts, all_f, all_dist, all_up = pts, f, dist, up
    for gate in cfg["pipeline.align_gates_m"]:
        pts, f, dist, up = all_pts, all_f, all_dist, all_up
        shift, angle = path.at(state, f)
        ray = turn(pts[:, :2] - path.xy[f], angle)
        eye = path.xy[f] + shift
        tree = cKDTree(model[:, :2]).query(eye + ray)[1]
        flat = np.maximum(np.hypot(*ray.T), 1e-6)       # measured distance seen from above
        ray = ray / flat[:, None]
        start = eye - model[tree, :2] - model[tree, 2:4] * up[:, None]
        miss = abs((start * perp(ray)).sum(1))          # how far the ray passes from the trunk's axis
        # Use only zones that lie fully on the trunk; a zone hanging over the edge makes it look wider.
        whole = miss + zone_width(cfg, dist) / 2 < model[tree, 4]
        f, dist, up, tree, flat, ray, start, miss = (v[whole] for v in (f, dist, up, tree, flat, ray, start, miss))
        m = model[tree]

        # Predict where the ray hits the outline. Working from the ray and not from the measured point
        # matters: range noise would otherwise pull opposite sides of the trunk together.
        rho = m[:, 4] + m[:, 5] * up
        for _ in range(3):
            hit = -(start * ray).sum(1) - np.sqrt(np.maximum(rho ** 2 - miss ** 2, 0))
            q = start + ray * hit[:, None]
            out = q / np.maximum(np.hypot(*q.T), 1e-6)[:, None]
            cos, sin = harmonics(out, orders[-1])
            a, b = m[:, 6::2], m[:, 7::2]
            rho = m[:, 4] + m[:, 5] * up + (a * cos + b * sin).sum(1)
        slope = ((b * cos - a * sin) * orders).sum(1)
        n = out - perp(out) * (slope / rho)[:, None]                # surface normal seen from above
        n = n / np.hypot(*n.T)[:, None]
        cos_inc = np.maximum(-(n * ray).sum(1), 0)
        res = cos_inc * (hit - flat) + footprint_shift(cfg, dist, cos_inc, m[:, 4])
        noise = np.hypot(cos_inc * noise_std(cfg, dist), np.sqrt(1 - np.minimum(cos_inc, 1) ** 2) * dist * pointing)
        near = abs(res) < gate
        rel = res / noise
        sd = spread_of(rel[near], 1.0)
        w = np.where(near, tukey(rel, sd, cfg["pipeline.tukey_cut"]), 0)
        use = w > 0
        root = np.sqrt(w[use]) / (sd * noise[use] * cfg["pipeline.align_sd_factor"])
        n = n[use]
        k, wn, tr, h = path.k[f[use]], path.w[f[use]], tree[use], up[use]
        swing = (n * perp(ray[use])).sum(1) * hit[use]
        pose = np.column_stack([n, swing])
        val = np.column_stack([pose * (1 - wn)[:, None], pose * wn[:, None], swing * path.yaw[f[use]], -n, -n * h[:, None], -np.ones(len(h)), -h,
                               -np.stack([cos[use], sin[use]], -1).reshape(len(h), -1)]) * root[:, None]
        ata, rhs = normal_equations(val, res[use] * root, k, tr, u, size, len(model))
        ata[:u, :u] += prior_ata
        rhs[:u] -= prior_ata @ state
        weight = 1 / (sd_model * np.where(np.arange(size) >= 5, model[:, 4:5], 1)) ** 2
        ata[np.arange(u, len(ata)), np.arange(u, len(ata))] += weight.ravel() + 1e-3
        rhs[u:] -= (weight * model).ravel()
        x = solve_positive(ata, rhs, u - 1)
        state, model = state + x[:u], model + x[u:].reshape(-1, size)
    return state


def register(cfg, out, pts, f, dist):
    """Find the pose correction that makes all views of each trunk agree.

    Takes usable points out to the alignment range. Returns ``(path, state)``, or None if no trunk was found.
    """
    coarse = Path(cfg, out, cfg["pipeline.coarse_node_m"])
    close = dist <= cfg["pipeline.max_fit_range_m"]
    seen = find_sightings(cfg, coarse, pts[close], f[close])
    if not seen:
        return None
    state, centres, radii = coarse_align(cfg, coarse, seen)
    counts = np.bincount([o.tree for o in seen], minlength=len(centres))
    solid = counts >= cfg["pipeline.landmark_min_sightings"]
    if not solid.any():
        return None
    fine = Path(cfg, out, cfg["pipeline.fine_node_m"])
    state = coarse.resample(state, fine)
    state = fine_align(cfg, fine, state, centres[solid], radii[solid], pts, f, dist)
    return fine, state
