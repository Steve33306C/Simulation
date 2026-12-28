"""Plantation block: tree positions, trunk meshes and ground-truth DBH."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import ConvexHull
from scipy.stats import truncnorm


STANDARD_ORDERS = (3, 4, 5)             # harmonics of the standard trunk model (plan 4.1)


@dataclass
class Tree:
    """One trunk. All ``true_*`` values are ground truth for metrics only."""
    tree_id: int
    x: float
    y: float
    vertices: np.ndarray
    triangles: np.ndarray
    true_section: np.ndarray      # cross-section outline at breast height, (n, 2)
    true_dbh: float               # primary truth: tape girth / pi (D4)
    true_area_dbh: float          # second truth: sqrt(4 * area / pi) (D4)
    nominal_dbh: float            # 2 * R0
    true_caliper: tuple           # (min, max) width


def tape_girth(points):
    """Length of a tight tape around a 2D outline (perimeter of its convex hull)."""
    return ConvexHull(points).area    # for 2D input scipy calls the perimeter "area"


def outline_area(points):
    """Area inside a closed 2D outline (shoelace formula)."""
    x, y = points.T
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def caliper_range(points, directions=180):
    """Smallest and largest width over all directions."""
    a = np.linspace(0, np.pi, directions, endpoint=False)
    proj = points @ np.stack([np.cos(a), np.sin(a)])
    width = np.ptp(proj, axis=0)
    return float(width.min()), float(width.max())


def bark_field(rng, n_z, n_theta, radius, step, height, corr, corr_vertical):
    """Random bark relief (n_z, n_theta): zero mean, ``height`` from lowest to highest point.

    Smoothed around the trunk and along it; points one correlation length apart correlate by 1/e.
    """
    white = rng.normal(size=(n_z, n_theta))
    around = np.fft.fftfreq(n_theta, 1 / n_theta) / radius      # waves per metre, times 2 pi
    along = 2 * np.pi * np.fft.fftfreq(n_z, step)
    smooth = np.exp(-((around * corr) ** 2 + (along[:, None] * corr_vertical) ** 2) / 8)
    h = np.fft.ifft2(np.fft.fft2(white) * smooth).real
    h -= h.mean()
    return h * height / np.ptp(h)


def make_tree(cfg, rng, tree_id, x, y, nominal_dbh):
    """Build one trunk mesh from the surface model in plan 4.1 and measure its true DBH."""
    bh, n = cfg["trunk.breast_height_m"], cfg["trunk.segments"]
    r0 = nominal_dbh / 2
    z = np.arange(round(cfg["trunk.height_m"] / cfg["trunk.layer_step_m"]) + 1) * cfg["trunk.layer_step_m"]
    layer = int(np.argmin(abs(z - bh)))
    if abs(z[layer] - bh) > 1e-9:
        raise ValueError("trunk.layer_step_m must place a mesh layer at breast height")
    th = np.arange(n) * 2 * np.pi / n

    shape = 1 + rng.uniform(0, cfg["trunk.out_of_round_max"]) * np.cos(2 * (th - rng.uniform(0, 2 * np.pi)))
    extra = rng.spawn(1)[0]             # own random stream, so finer harmonics leave the rest of the plot unchanged
    for k in cfg["trunk.harmonic_orders"]:
        source = rng if k in STANDARD_ORDERS else extra
        shape = shape + source.uniform(0, cfg["trunk.harmonic_max"]) * np.cos(k * (th - source.uniform(0, 2 * np.pi)))
    taper = rng.uniform(cfg["trunk.taper_min_per_m"], cfg["trunk.taper_max_per_m"])
    lean = np.tan(np.radians(rng.uniform(0, cfg["trunk.lean_max_deg"])))
    lean_dir = rng.uniform(0, 2 * np.pi)
    bark_h = rng.uniform(cfg["trunk.bark_min_m"], cfg["trunk.bark_max_m"])
    bark = bark_field(rng, len(z), n, r0, cfg["trunk.layer_step_m"], bark_h, cfg["trunk.bark_corr_m"],
                      cfg["trunk.bark_corr_vertical_m"])

    up = (z - bh)[:, None]
    r = r0 * shape[None, :] * (1 - taper * up) + bark
    vx = x + lean * np.cos(lean_dir) * up + r * np.cos(th)
    vy = y + lean * np.sin(lean_dir) * up + r * np.sin(th)
    verts = np.stack([vx, vy, np.broadcast_to(z[:, None], r.shape)], axis=-1)

    i, j = np.meshgrid(np.arange(len(z) - 1), np.arange(n), indexing="ij")
    a, b = i * n + j, i * n + (j + 1) % n
    tris = np.concatenate([np.stack([a, b, b + n], -1).reshape(-1, 3), np.stack([a, b + n, a + n], -1).reshape(-1, 3)])

    section = verts[layer, :, :2].copy()
    return Tree(tree_id, x, y, verts.reshape(-1, 3), tris, section, tape_girth(section) / np.pi,
                float(np.sqrt(4 * outline_area(section) / np.pi)), nominal_dbh, caliper_range(section))


def make_pipe(radius, height, x, y, segments):
    """Upright round pipe standing on z = 0, for the bench calibration. Returns ``(vertices, triangles)``."""
    th = np.arange(segments) * 2 * np.pi / segments
    ring = np.stack([x + radius * np.cos(th), y + radius * np.sin(th)], -1)
    verts = np.vstack([np.column_stack([ring, np.full(segments, z)]) for z in (0.0, height)])
    a, b = np.arange(segments), (np.arange(segments) + 1) % segments
    return verts, np.vstack([np.stack([a, b, b + segments], -1), np.stack([a, b + segments, a + segments], -1)])


def make_plot(cfg, index):
    """Generate plantation block number ``index``. Rows run along x and are stacked along y."""
    rng = cfg.rng("plot", index)
    mean, sd = cfg["plot.dbh_mean_m"], cfg["plot.dbh_sd_m"]
    lo, hi = (cfg["plot.dbh_min_m"] - mean) / sd, (cfg["plot.dbh_max_m"] - mean) / sd
    trees = []
    for row in range(cfg["plot.rows"]):
        for col in range(cfg["plot.trees_per_row"]):
            dx, dy = rng.normal(0, cfg["plot.position_jitter_m"], 2)
            dbh = truncnorm.rvs(lo, hi, loc=mean, scale=sd, random_state=rng)
            missing = rng.random() < cfg["plot.missing_prob"]
            if not missing:
                s = cfg["plot.spacing_m"]
                trees.append(make_tree(cfg, rng, len(trees), col * s + dx, row * s + dy, float(dbh)))
    return trees
