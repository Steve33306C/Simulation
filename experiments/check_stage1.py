"""Quick look at one plot: build, scan and pose model. Writes results/checks/stage1.png.

Run: python -m experiments.check_stage1
"""
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

from forestsim.config import ROOT, Config
from forestsim.pipeline.preprocess import select_zones, to_world
from forestsim.plot_gen import make_plot
from forestsim.pose import estimate_pose
from forestsim.raycache import clean_scan, true_hit_ids
from forestsim.sensor import draw_device, measure
from forestsim.trajectory import make_trajectory

INK, MUTED, GRID, BLUE, ORANGE = "#191919", "#666666", "#e7e7e7", "#257de0", "#f47230"

cfg = Config.load()
trees, traj = make_plot(cfg, 0), make_trajectory(cfg, 0)
t0 = time.time()
scan = clean_scan(cfg, 0, trees, traj)
print(f"{len(trees)} trees, {len(traj.t)} frames, path {traj.path_length:.0f} m, scan ready in {time.time() - t0:.0f} s")

rng = cfg.rng("trial", 0)
frames = measure(cfg, rng, draw_device(cfg, rng), scan)
r = frames.range
est_rot, est_pos = estimate_pose(cfg, rng, traj.t, traj.rot, traj.pos)
drift = np.linalg.norm((est_pos - traj.pos)[:, :2], axis=1)
head = np.degrees([np.arctan2(a[1, 2], a[0, 2]) for a in est_rot]) - np.degrees([np.arctan2(a[1, 2], a[0, 2]) for a in traj.rot])
print(f"horizontal pose error: max {drift.max():.2f} m; heading error at end {(head[-1] + 180) % 360 - 180:+.2f} deg")

# What the data could support per tree, judged with ground truth (not part of the pipeline).
ids, bh = true_hit_ids(cfg, 0), cfg["trunk.breast_height_m"]
usable = select_zones(cfg, frames, cfg["pipeline.max_fit_range_m"])
on_tree = (ids >= 0) & (ids < len(trees))
print(f"trunk zones within fitting range that the pipeline keeps: {usable[on_tree & (r < cfg['pipeline.max_fit_range_m'])].mean():.0%}")
print("tree  DBH cm  widest view (kept zones)  slice points  arc deg  arc deg (1 point is enough)")
for tr in trees:
    p, f, z = to_world(cfg, frames, usable & (ids == tr.tree_id), traj.rot, traj.pos)
    keep = abs(p[:, 2] - bh) <= cfg["metrics.slice_half_height_m"]
    f, z, p = f[keep], z[keep], p[keep]
    ang = np.degrees(np.arctan2(p[:, 1] - tr.y, p[:, 0] - tr.x)) % 360
    step = cfg["metrics.arc_bin_deg"]
    counts = np.bincount((ang // step).astype(int))
    arc, arc_any = (step * (counts >= n).sum() for n in (cfg["metrics.arc_min_points"], 1))
    width = max(np.bincount(np.unique(np.stack([f, z % cfg["sensor.zones_h"]]), axis=1)[0]), default=0)
    print(f"{tr.tree_id:4d}  {tr.true_dbh * 100:6.1f}  {width:10d}  {keep.sum():20d}  {arc:8.0f}  {arc_any:8.0f}")

plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": MUTED, "xtick.color": MUTED,
                     "ytick.color": MUTED, "axes.edgecolor": "#c2c2c2", "axes.titlecolor": INK})
fig, ax = plt.subplots(1, 3, figsize=(15, 5), gridspec_kw={"width_ratios": [1.25, 1.1, 1]})
for tr in trees:
    ax[0].add_patch(plt.Circle((tr.x, tr.y), tr.true_dbh / 2, color=MUTED))
ax[0].plot(*traj.pos[:, :2].T, color=BLUE, lw=2, label="True path")
ax[0].plot(*est_pos[:, :2].T, color=ORANGE, lw=2, label="Phone's estimated path")
ax[0].set(aspect="equal", xlabel="x (m)", ylabel="y (m)", title="Plot from above (trunks in grey, to scale)")
ax[0].legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2, frameon=False)

k = int(np.argmax((usable & on_tree).sum(1)))
cmap = LinearSegmentedColormap.from_list("blue", ["#cce3fd", "#257de0", "#0e3d7e"])
im = ax[1].imshow(r[k].reshape(cfg["sensor.zones_v"], -1), cmap=cmap, vmin=1, vmax=cfg["sensor.range_max_m"])
ax[1].set(xlabel="Zone column", ylabel="Zone row", title=f"Range image, frame {k} (white: no return)")
fig.colorbar(im, ax=ax[1], shrink=0.55, label="Range (m)")

s = traj.t * cfg["trajectory.speed_m_s"]
for i in range(20):
    p = estimate_pose(cfg, cfg.rng("drift-demo", i), traj.t, traj.rot, traj.pos)[1]
    ax[2].plot(s, 100 * np.linalg.norm((p - traj.pos)[:, :2], axis=1), color=BLUE, lw=0.8, alpha=0.5)
ax[2].set(xlabel="Distance walked (m)", ylabel="Horizontal position error (cm)", title="Random pose drift, 20 example walks")
for a in (ax[0], ax[2]):
    a.grid(color=GRID, lw=0.6)
    a.set_axisbelow(True)
    a.spines[["top", "right"]].set_visible(False)
fig.tight_layout()
out = ROOT / "results" / "checks"
out.mkdir(parents=True, exist_ok=True)
fig.savefig(out / "stage1.png", dpi=110)
