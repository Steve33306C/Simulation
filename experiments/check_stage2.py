"""One full trial with every error on: simulate, measure, compare with the truth.

Run: python -m experiments.check_stage2 [--plot 100] [--seed 0]
Writes results/checks/stage2.png. Plots 100 and up are for development; experiments use plots 0-9.
"""
import argparse
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from forestsim.config import ROOT, Config
from forestsim.metrics import hectare_hours, per_tree, summarise
from forestsim.pipeline.run import map_points, measure_trees
from forestsim.simulate import simulate

INK, MUTED, GRID, BLUE, ORANGE = "#191919", "#666666", "#e7e7e7", "#257de0", "#f47230"


def slice_points(cfg, out, tree, offset):
    """Slice points near one tree, relative to it. ``offset`` moves the phone's map onto the true one."""
    p = map_points(cfg, out).xyz
    p = p[abs(p[:, 2] - cfg["trunk.breast_height_m"]) <= cfg["metrics.slice_half_height_m"], :2] - [tree.x, tree.y] - offset
    return p[np.hypot(*p.T) < 1.0]


def main():
    a = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    a.add_argument("--plot", type=int, default=100)
    a.add_argument("--seed", type=int, default=0)
    a = a.parse_args()
    cfg = Config.load()
    t0 = time.time()
    out, truth = simulate(cfg, a.plot, a.seed)
    t1 = time.time()
    measured = measure_trees(cfg, out)
    t2 = time.time()
    rows = per_tree(cfg, measured, truth.trees, plot=a.plot)
    s = summarise(cfg, rows)

    print(f"Plot {a.plot}, walk {a.seed}. Simulation {t1 - t0:.0f} s, pipeline {t2 - t1:.0f} s.")
    d, c = truth.device, truth.calibration
    print(f"Sensor offset {d.offset * 1e3:+.2f} mm, scale {d.scale:+.3%}; calibration found {c.offset * 1e3:+.2f} mm, {c.scale:+.3%}")
    print("tree  tape DBH  area DBH |  est. A   error |  est. B   error | arc  points   (mm, error against tape)")
    for r in rows:
        if r["false"]:
            print(f"   -  false detection, {r['dbh'] * 1e3:.0f} mm")
        elif not r["found"]:
            print(f"{r['tree']:4d}  {r['true_tape'] * 1e3:8.1f}  {r['true_area'] * 1e3:8.1f} |  missed")
        else:
            t, u, x, y = (r[k] * 1e3 for k in ("true_tape", "true_area", "dbh_a", "dbh_b"))
            print(f"{r['tree']:4d}  {t:8.1f}  {u:8.1f} | {x:7.1f}  {x - t:+6.1f} | {y:7.1f}  {y - t:+6.1f} | {r['arc_deg']:3.0f}  {r['points']:5d}"
                  + ("   low coverage, A used" if r["low_coverage"] else ""))
    print(f"Detected {s['detected']:.0%}, false {s['false']}, arc >= {cfg['pipeline.min_arc_deg']:.0f} deg: {s['arc_ok']:.0%}, "
          f"walking time {hectare_hours(cfg):.2f} h/ha")
    for k in ("headline_vs_tape", "A_vs_tape", "B_vs_tape", "A_vs_area", "B_vs_area"):
        v = s[k]
        print(f"{k:17s} bias {v['bias_mm']:+5.1f} mm, RMSE {v['rmse_mm']:4.1f} mm, within 5%: {v['within_5pct']:.0%}")

    found = [r for r in rows if r["found"]]
    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": MUTED, "xtick.color": MUTED,
                         "ytick.color": MUTED, "axes.edgecolor": "#c2c2c2", "axes.titlecolor": INK})
    fig, ax = plt.subplots(1, 3, figsize=(15, 5))
    x, y = (100 * np.array([r[k] for r in found]) for k in ("true_tape", "dbh"))
    lim = np.array([min(x.min(), y.min()) - 2, max(x.max(), y.max()) + 2])
    tol = cfg["metrics.h1_tolerance"]
    ax[0].fill_between(lim, lim * (1 - tol), lim * (1 + tol), color=GRID, label=f"Within {tol:.0%}")
    ax[0].plot(lim, lim, color=MUTED, lw=1)
    ax[0].scatter(x, y, s=36, color=BLUE, edgecolor="white", lw=0.8, zorder=3, label="Trees")
    ax[0].set(xlim=lim, ylim=lim, aspect="equal", xlabel="Tape DBH, true (cm)", ylabel="Estimated DBH (cm)",
              title=f"One walk, {len(found)} trees")
    ax[0].legend(frameon=False, loc="upper left")

    tree = truth.trees[found[len(found) // 2]["tree"]]
    near = min(measured, key=lambda m: np.hypot(m.x - tree.x, m.y - tree.y))
    offset = np.array([near.x - tree.x, near.y - tree.y]) - (tree.true_section.mean(0) - [tree.x, tree.y])
    outline = np.vstack([tree.true_section, tree.true_section[:1]]) - [tree.x, tree.y]
    raw = cfg.override({"pipeline.registration": False})
    for axis, conf, off, title in ((ax[1], raw, 0 * offset, "before alignment"), (ax[2], cfg, offset, "after alignment")):
        axis.scatter(*(100 * slice_points(conf, out, tree, off)).T, s=6, color=ORANGE, label="Lidar points")
        axis.plot(*(100 * outline).T, color=INK, lw=1.5, label="True outline")
        axis.set(xlim=(-60, 60), ylim=(-60, 60), aspect="equal", xlabel="x (cm)", ylabel="y (cm)",
                 title=f"Tree {tree.tree_id} at 1.3 m, {title}")
        axis.legend(frameon=False, loc="upper left")
    for axis in ax:
        axis.grid(color=GRID, lw=0.6)
        axis.set_axisbelow(True)
        axis.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    folder = ROOT / "results" / "checks"
    folder.mkdir(parents=True, exist_ok=True)
    fig.savefig(folder / "stage2.png", dpi=110)


if __name__ == "__main__":
    main()
