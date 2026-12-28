"""Compare pipeline results with ground truth. The only analysis code that may use the truth."""
import numpy as np

from .trajectory import passes

ESTIMATORS = {"headline": "dbh", "A": "dbh_a", "B": "dbh_b"}
TRUTHS = {"tape": "true_dbh", "area": "true_area_dbh"}


def fit_rigid(a, b):
    """Rotation and shift that best map 2D points ``a`` onto ``b``."""
    ma, mb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ma).T @ (b - mb))
    rot = (u @ np.diag([1, np.sign(np.linalg.det(u @ vt))]) @ vt).T
    return rot, mb - rot @ ma


def nearest_pairs(a, b, gate):
    """One-to-one pairs (i, j), closest first, no farther apart than ``gate``."""
    d = np.linalg.norm(a[:, None] - b[None], axis=2)
    pairs = []
    for k in np.argsort(d, axis=None):
        i, j = np.unravel_index(k, d.shape)
        if d[i, j] > gate:
            break
        if all(i != p and j != q for p, q in pairs):
            pairs.append((int(i), int(j)))
    return pairs


def match(cfg, measured, trees):
    """Match measured to true trees. Returns pairs of (measured index, tree index).

    The phone's map as a whole may be shifted and turned, which does not affect DBH, so it is first laid
    over the true tree positions. The final match uses the plan's 0.5 m limit.
    """
    if not measured:
        return []
    a, b = np.array([[m.x, m.y] for m in measured]), np.array([[t.x, t.y] for t in trees])
    moved = a
    for gate in cfg["metrics.map_fit_gates_m"]:
        pairs = nearest_pairs(moved, b, gate)
        if len(pairs) >= 3:
            i, j = np.array(pairs).T
            rot, shift = fit_rigid(a[i], b[j])
            moved = a @ rot.T + shift
    return nearest_pairs(moved, b, cfg["metrics.match_gate_m"])


def per_tree(cfg, measured, trees, **labels):
    """One row (dict) per true tree, plus one per false detection. Lengths in metres."""
    pairs = dict((j, i) for i, j in match(cfg, measured, trees))
    rows = []
    for j, t in enumerate(trees):
        row = {**labels, "tree": j, "found": j in pairs, "false": False, "true_tape": t.true_dbh, "true_area": t.true_area_dbh}
        if j in pairs:
            m = measured[pairs[j]]
            row.update(dbh=m.dbh, dbh_a=m.dbh_a, dbh_b=m.dbh_b, arc_deg=m.arc_deg, points=m.points,
                       mean_range=m.mean_range, low_coverage=m.low_coverage)
        rows.append(row)
    for i in set(range(len(measured))) - set(pairs.values()):
        rows.append({**labels, "tree": -1, "found": False, "false": True, "dbh": measured[i].dbh})
    return rows


def summarise(cfg, rows):
    """Detection, coverage and error statistics over all rows, every estimator against both truths."""
    real, found = [r for r in rows if not r["false"]], [r for r in rows if r["found"]]
    arc = np.array([r["arc_deg"] for r in found])
    out = {"trees": len(real), "detected": len(found) / len(real), "false": sum(r["false"] for r in rows),
           "arc_ok": float((arc >= cfg["pipeline.min_arc_deg"]).sum() / len(real))}
    plots = np.array([r.get("plot", 0) for r in found])
    names, where = np.unique(plots, return_inverse=True)
    rng = cfg.rng("bootstrap")
    if not found:
        return out
    for est, key in ESTIMATORS.items():
        for name in TRUTHS:
            true = np.array([r["true_" + name] for r in found])
            err = np.array([r[key] for r in found]) - true
            good, means, shares = abs(err / true) <= cfg["metrics.h1_tolerance"], [], []
            count, err_sum, good_sum = (np.bincount(where, v) for v in (np.ones(len(err)), err, good))
            for _ in range(cfg["metrics.bootstrap_samples"] if len(names) > 1 else 0):
                pick = rng.choice(len(names), len(names))
                means.append(err_sum[pick].sum() / count[pick].sum())
                shares.append(good_sum[pick].sum() / count[pick].sum())
            out[f"{est}_vs_{name}"] = {
                "bias_mm": 1e3 * err.mean(), "rmse_mm": 1e3 * np.sqrt((err ** 2).mean()),
                "median_abs_mm": 1e3 * np.median(abs(err)), "within_5pct": float(good.mean()),
                "within_5pct_ci": [float(v) for v in np.quantile(shares, [0.025, 0.975])] if shares else None,
                "bias_ci_mm": [1e3 * float(v) for v in np.quantile(means, [0.025, 0.975])] if means else None}
    return out


def hectare_hours(cfg):
    """Walking time for a square hectare with the same walking pattern, including moves between passes."""
    T, s, side = "trajectory.", cfg["plot.spacing_m"], 100.0
    rows = round(side / s)
    if cfg[T + "pattern"] == "loops":
        length = rows * rows * 2 * np.pi * cfg[T + "loop_radius_m"] + (rows * rows - 1) * s
    else:
        ys = [p[0] for p in passes(cfg.override({"plot.rows": rows}))]
        length = len(ys) * ((rows - 1) * s + 2 * cfg[T + "lane_margin_m"]) + np.abs(np.diff(ys)).sum()
    return float(length / cfg[T + "speed_m_s"] / 3600)
