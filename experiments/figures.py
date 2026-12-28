"""Figures of plan section 8, drawn from the experiment summaries into results/figures/."""
import json

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from forestsim.config import ROOT, Config  # noqa: E402

OUT = ROOT / "results" / "figures"
INK, MUTED, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
BLUES = ("#9cc6f5", "#257de0", "#0d3f78")          # light to dark, for ordered classes
GOOD, WARN, BAD = "#0aac23", "#fbb315", "#dc3c3d"
plt.rcParams.update({"font.size": 10, "font.family": "Segoe UI", "text.color": INK, "axes.labelcolor": INK, "axes.edgecolor": AXIS,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
                     "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False, "axes.titlesize": 11,
                     "axes.titleweight": "bold", "axes.titlelocation": "left", "legend.frameon": False, "lines.linewidth": 2,
                     "lines.markersize": 7, "figure.dpi": 100, "savefig.dpi": 160, "figure.constrained_layout.use": True})


def save(fig, name, title, caption):
    fig.suptitle(title, x=0.01, ha="left", fontsize=13, fontweight="bold")
    fig.supxlabel(caption, x=0.01, ha="left", fontsize=8.5, color=MUTED)
    OUT.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT / f"{name}.png", facecolor="white")
    plt.close(fig)


def sample(summaries):
    s = summaries[0]
    return f"{s['walks']} walks and {s['trees']} tree measurements ({s['distinct_trees']} different trees) per point. Every 3rd frame, 4 × 4 sub-rays."


def tape(s, key):
    return s["headline_vs_tape"][key] if "headline_vs_tape" in s else np.nan


def within_axis(ax, title="Trees within ±5% of the true DBH"):
    ax.axhline(90, color=INK, lw=1.2, ls="--")
    ax.annotate("H1 pass mark, 90%", (1, 90), xycoords=("axes fraction", "data"), xytext=(-2, 3), textcoords="offset points", ha="right", fontsize=8.5, color=INK)
    ax.set(ylim=(0, 104), ylabel="Share of measured trees (%)", title=title)


def bias_axis(ax, title="Mean DBH error"):
    ax.axhspan(-5, 5, color=GRID, alpha=0.6, zorder=0)
    ax.axhline(0, color=AXIS, lw=1)
    ax.annotate("H1 pass band, ±5 mm", (1, 5), xycoords=("axes fraction", "data"), xytext=(-2, 3), textcoords="offset points", ha="right", fontsize=8.5, color=INK)
    ax.set(ylabel="Mean DBH error (mm)", title=title)


def error_budget(res):
    rows = [s for s in res["E2"] if not s["config"].startswith("all errors")] + [{**s, "config": "none (trunk shape only)"} for s in res.get("E1", [])[:1]]
    rows = [s for s in rows if s["config"] != "mixed zones, first peak"]
    rows.sort(key=lambda s: tape(s, "rmse_mm"))
    y = np.arange(len(rows))
    fig, (a, b) = plt.subplots(1, 2, figsize=(10.5, 5), sharey=True)
    for ax, key, name in ((a, "rmse_mm", "Typical error (RMSE)"), (b, "bias_mm", "Mean error (bias)")):
        v = [tape(s, key) for s in rows]
        ax.barh(y, v, height=0.62, color=BLUE)
        lo, hi = min(0, *v), max(0, *v)
        room = 0.16 * (hi - lo)
        ax.set_xlim(lo - room * (lo < 0), hi + room)
        for i, q in enumerate(v):
            ax.annotate(f"{q:.1f}" if key == "rmse_mm" else f"{q:+.1f}", (q, i), xytext=(4 if q >= 0 else -4, 0), textcoords="offset points",
                        va="center", ha="left" if q >= 0 else "right", fontsize=8.5)
        ax.axvline(0, color=AXIS, lw=1)
        ax.set(xlabel="DBH error (mm)", title=name)
        ax.grid(axis="y", visible=False)
    a.set_yticks(y, [s["config"] for s in rows])
    save(fig, "1_error_budget", "Effect of each error source on its own (E2)",
         "All other errors off, alignment on. 100 walks per bar; 10 for sources without randomness (none, mean range rule, thermal, sync).")


def by_distance(res, read_rows):
    from .report import sweep
    pts = sweep(res["E3"], "trajectory.row_distance_m")
    rows = read_rows("E3")
    x = [p[0] for p in pts]
    classes = ((0, 0.27, "under 27 cm"), (0.27, 0.33, "27 to 33 cm"), (0.33, 9, "over 33 cm"))
    fig, ax = plt.subplots(1, 3, figsize=(13, 4.4))
    for (lo, hi, name), col in zip(classes, BLUES):
        good, seen, bias = [], [], []
        for _, s in pts:
            real = [r for r in rows[s["config"], s["label"]] if not r["false"] and lo <= r["true_tape"] < hi]
            err = np.array([[r["dbh"] - r["true_tape"], r["true_tape"]] for r in real if r["found"]]).reshape(-1, 2)
            good.append(100 * np.mean(abs(err[:, 0] / err[:, 1]) <= 0.05) if len(err) else np.nan)
            bias.append(1e3 * err[:, 0].mean() if len(err) else np.nan)
            seen.append(100 * len(err) / len(real))
        for a, v in zip(ax, (good, bias, seen)):
            a.plot(x, v, "o-", color=col, label=name)
    within_axis(ax[0])
    bias_axis(ax[1])
    ax[2].axhline(95, color=INK, lw=1.2, ls="--")
    ax[2].annotate("H3 pass mark, 95%", (1, 95), xycoords=("axes fraction", "data"), xytext=(-2, -12), textcoords="offset points", ha="right", fontsize=8.5)
    ax[2].set(ylim=(0, 104), ylabel="Share of all trees (%)", title="Trees detected and measured")
    for a in ax:
        a.set_xlabel("Walking distance from the row (m)")
    ax[0].legend(title="True DBH", loc="lower left")
    save(fig, "2_distance", "Effect of scanning distance (E3)", "Both sides of each row walked, all errors on. " + sample(res["E3"]))


def pose_sweeps(res):
    from .report import sweep, tolerance
    specs = (("pose.drift_frac", 100, "Position drift (% of distance walked)"), ("pose.jitter_pos_m", 1e3, "Position jitter (mm)"),
             ("pose.gyro_bias_std_deg_s", 1, "Gyro bias (deg/s)"))
    fig, ax = plt.subplots(2, 3, figsize=(13, 7.4), sharey="row")
    for j, (param, scale, label) in enumerate(specs):
        for name, col in (("alignment on", BLUE), ("alignment off", ORANGE)):
            pts = [(x * scale, s) for x, s in sweep(res["E4"], param, name)]
            x = [p[0] for p in pts]
            ax[0, j].plot(x, [100 * tape(s, "within_5pct") for _, s in pts], "o-", color=col, label=name)
            ax[1, j].plot(x, [tape(s, "bias_mm") for _, s in pts], "o-", color=col, label=name)
            limit = tolerance(pts)[0]
            if name == "alignment on" and limit is not None:
                for a in ax[:, j]:
                    a.axvline(limit, color=MUTED, lw=1.2, ls=":")
                ax[0, j].annotate(f"H1 fails\nbeyond {limit:.2g}", (limit, 12), xytext=(4, 0), textcoords="offset points", fontsize=8.5)
        within_axis(ax[0, j], ("Trees within ±5% of the true DBH", "", "")[j])
        bias_axis(ax[1, j], ("Mean DBH error", "", "")[j])
        ax[1, j].set_xlabel(label)
        if j:
            ax[0, j].set_ylabel(""), ax[1, j].set_ylabel("")
    ax[0, 0].legend(loc="center right")
    save(fig, "3_pose_error", "Tolerance to phone tracking errors, with and without alignment (E4)",
         "One error varied at a time, all others at their defaults. " + sample(res["E4"]))


def coverage(res, read_rows):
    rows = [r for g in read_rows("E5").values() for r in g if r["found"]]
    arc = np.array([r["arc_deg"] for r in rows])
    err = 100 * np.array([abs(r["dbh"] / r["true_tape"] - 1) for r in rows])
    fig, (a, b) = plt.subplots(1, 2, figsize=(12, 4.8), width_ratios=(1.1, 1))
    x, mid, hi, n = [], [], [], []
    for lo in range(0, 360, 30):
        e = err[(arc > lo) & (arc <= lo + 30)]
        if len(e) >= 50:
            x.append(lo + 15), mid.append(np.median(e)), hi.append(np.quantile(e, 0.9)), n.append(len(e))
    a.plot(x, hi, "o-", color=ORANGE, label="9 of 10 trees are better than this")
    a.plot(x, mid, "o-", color=BLUE, label="Median tree")
    a.axhline(5, color=INK, lw=1.2, ls="--")
    a.annotate("±5%", (0, 5), xycoords=("axes fraction", "data"), xytext=(4, 3), textcoords="offset points", fontsize=8.5)
    a.axvline(240, color=MUTED, lw=1.2, ls=":")
    a.annotate("H3: 240°", (240, 1), xycoords=("data", "axes fraction"), xytext=(-4, -12), textcoords="offset points", fontsize=8.5, ha="right")
    a.set(xlabel="Part of the trunk's outline seen (degrees, 30° groups)", ylabel="Size of DBH error (%)", title="Error by coverage, all patterns", ylim=(0, None), xlim=(0, 365))
    a.legend(loc="upper left", bbox_to_anchor=(0, 0.93))
    s = res["E5"][::-1]
    y = np.arange(len(s))
    b.barh(y + 0.19, [100 * tape(q, "within_5pct") for q in s], height=0.34, color=BLUE, label="Within ±5%")
    b.barh(y - 0.19, [100 * q["arc_ok"] for q in s], height=0.34, color=ORANGE, label="Arc of at least 240°")
    for i, q in enumerate(s):
        for dy, v in ((0.19, 100 * tape(q, "within_5pct")), (-0.19, 100 * q["arc_ok"])):
            b.annotate(f"{v:.0f}", (v, i + dy), xytext=(3, 0), textcoords="offset points", va="center", fontsize=8.5)
    b.set_yticks(y, [f"{q['config'].replace(' (default)', '')}\n{q['hours_per_ha']:.1f} h/ha" for q in s])
    b.set(xlabel="Share of trees (%)", title="Walking patterns", xlim=(0, 108))
    b.grid(axis="y", visible=False)
    b.legend(loc="upper center", bbox_to_anchor=(0.4, -0.13), ncols=2)
    save(fig, "4_coverage", "How much of the trunk must be seen? (E5)", "All errors on. " + sample(res["E5"]).replace("per point", "per pattern"))


def residual_range_error(res):
    from .report import sweep
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.6), sharey=True)
    for a, param, scale, label in ((ax[0], "sensor.extra_offset_m", 1e3, "Remaining range offset (mm)"), (ax[1], "sensor.extra_scale", 100, "Range scale error (%)")):
        for block, col in (("normal walk", BLUE), ("perfect pose, alignment off", ORANGE)):
            pts = sweep(res["E6"], param, block)
            if param.endswith("scale"):
                pts = sweep(res["E6"], "sensor.extra_offset_m", block)[:1] + pts
            a.plot([scale * x for x, _ in pts], [tape(s, "bias_mm") for _, s in pts], "o-", color=col, label=block)
        bias_axis(a, "")
        a.set_xlabel(label)
    ax[1].set_ylabel("")
    ax[0].legend(loc="lower left")
    save(fig, "5_range_error", "Effect of range errors left after calibration (E6)", sample(res["E6"]))


def data_amount(res):
    from .report import sweep
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.6))
    for param, col, name in (("trajectory.frame_decimation", BLUE, "fewer frames used"), ("trajectory.speed_m_s", ORANGE, "faster walking")):
        pts = sorted((s["points_median"], s) for _, s in sweep(res["E7"], param))
        x = [p[0] for p in pts]
        ax[0].plot(x, [100 * tape(s, "within_5pct") for _, s in pts], "o-", color=col, label=name)
        ax[1].plot(x, [tape(s, "rmse_mm") for _, s in pts], "o-", color=col, label=name)
    within_axis(ax[0])
    ax[1].set(ylabel="RMSE of DBH (mm)", title="Typical error", ylim=(0, None))
    for a in ax:
        a.set_xscale("log")
        a.set_xlabel("Points per tree in the 10 cm slice (median, log scale)")
    ax[0].legend(loc="lower right")
    save(fig, "6_points", "How much data does each tree need? (E7)", "All errors on. " + sample(res["E7"]))


def headline(res, read_rows):
    s = res["E8"][0]
    rows = [r for r in next(iter(read_rows("E8").values())) if r["found"]]
    true, est = (100 * np.array([r[k] for r in rows]) for k in ("true_tape", "dbh"))
    fig, (a, b) = plt.subplots(1, 2, figsize=(11.5, 5))
    lim = np.array([min(true.min(), est.min()) - 1, max(true.max(), est.max()) + 1])
    a.fill_between(lim, 0.95 * lim, 1.05 * lim, color=GRID, alpha=0.8, label="±5%", lw=0)
    a.plot(lim, lim, color=INK, lw=1, label="Perfect")
    a.scatter(true, est, s=9, color=BLUE, alpha=0.35, lw=0, label="One tree in one walk")
    a.set(xlim=lim, ylim=lim, aspect="equal", xlabel="True DBH, girth/π (cm)", ylabel="Estimated DBH (cm)", title="Estimated and true DBH")
    a.legend(loc="upper left")
    err = 10 * (est - true)
    edge = np.ceil(np.quantile(abs(err), 0.998) / 5) * 5
    out = int((abs(err) > edge).sum())
    b.hist(err, bins=np.arange(-edge, edge + 1, 2), color=BLUE, edgecolor="white", lw=0.8)
    b.axvline(0, color=INK, lw=1)
    b.axvline(err.mean(), color=ORANGE, lw=2, ls="--")
    b.annotate(f"mean {err.mean():+.1f} mm", (err.mean(), 1), xycoords=("data", "axes fraction"), xytext=(5, -10), textcoords="offset points")
    b.set(xlabel="DBH error (mm)", ylabel="Tree measurements", title=f"Errors: {100 * tape(s, 'within_5pct'):.1f}% within ±5%")
    save(fig, "7_headline", "Full realistic simulation (E8)", sample(res["E8"]).replace(" per point", "") + (f" {out} errors lie outside the histogram." if out else ""))


def map_run():
    """One walk for the map, simulated once and kept in results/E8/map.json."""
    path = ROOT / "results" / "E8" / "map.json"
    if path.exists():
        return json.loads(path.read_text())
    from forestsim.metrics import fit_rigid, match
    from forestsim.pipeline.run import measure_trees
    from forestsim.simulate import simulate
    cfg = Config.load()
    out, truth = simulate(cfg, 0, 0)
    found = measure_trees(cfg, out)
    pairs = match(cfg, found, truth.trees)
    i, j = np.array(pairs).T
    a, b = np.array([[m.x, m.y] for m in found]), np.array([[t.x, t.y] for t in truth.trees])
    rot, shift = fit_rigid(a[i], b[j])
    data = {"walk": truth.traj.pos[::20, :2].round(3).tolist(),
            "trees": [[t.x, t.y, t.true_dbh] for t in truth.trees],
            "found": [[*map(float, a[p] @ rot.T + shift), found[p].dbh, truth.trees[q].true_dbh] for p, q in pairs]}
    path.write_text(json.dumps(data))
    return data


def plot_map(res):
    d = map_run()
    walk, trees, found = (np.array(d[k]) for k in ("walk", "trees", "found"))
    fig, ax = plt.subplots(figsize=(10.5, 7.2))
    ax.plot(*walk.T, color=AXIS, lw=1.5, label="Path walked", zorder=1)
    ax.plot(*walk[0], "o", color=MUTED, ms=6)
    ax.annotate("start", walk[0], xytext=(5, 6), textcoords="offset points", fontsize=8.5, color=MUTED)
    ax.scatter(trees[:, 0], trees[:, 1], s=190, facecolor="none", edgecolor=INK, lw=1.2, label="True trunk", zorder=2)
    err = 100 * (found[:, 2] / found[:, 3] - 1)
    for lo, hi, col, mk, name in ((0, 2.5, GOOD, "o", "Error under 2.5%"), (2.5, 5, WARN, "s", "Error 2.5 to 5%"), (5, 1e9, BAD, "X", "Error over 5%")):
        m = (abs(err) >= lo) & (abs(err) < hi)
        if m.any():
            ax.scatter(found[m, 0], found[m, 1], s=60, color=col, marker=mk, label=name, zorder=3)
    for (x, y, dbh, _), e in zip(found, err):
        ax.annotate(f"{100 * dbh:.1f} cm\n{e:+.1f}%", (x, y), xytext=(11, 0), textcoords="offset points", va="center", fontsize=8.5, zorder=4,
                    bbox={"facecolor": "white", "edgecolor": "none", "pad": 0.5, "alpha": 0.8})
    ax.set(aspect="equal", xlabel="Along the rows (m)", ylabel="Across the rows (m)")
    ax.legend(loc="upper left", bbox_to_anchor=(1, 1))
    save(fig, "8_map", "Measured trees on the plot map (E8, plot 0, walk 0)",
         f"One walk, {len(trees)} trees, {len(found)} measured. Markers are not to scale. Labels: estimated DBH and its error.")


def mismatch(res):
    rows = [{**res["E8"][0], "config": "E8: full realistic"}, *res["E9"]][::-1]
    y = np.arange(len(rows))
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    v = [100 * tape(s, "within_5pct") for s in rows]
    a.barh(y, v, height=0.6, color=[BLUE] * (len(rows) - 1) + [MUTED])
    for i, q in enumerate(v):
        a.annotate(f"{q:.1f}", (q, i), xytext=(-5, 0), textcoords="offset points", ha="right", va="center", color="white", fontsize=9)
    a.axvline(90, color=INK, lw=1.2, ls="--")
    a.annotate("H1: 90%", (90, 1), xycoords=("data", "axes fraction"), xytext=(-4, 2), textcoords="offset points", ha="right", fontsize=8.5)
    a.set(xlabel="Share of measured trees (%)", title="Trees within ±5%", xlim=(0, 104))
    a.set_yticks(y, [s["config"] for s in rows])
    m, ci = np.array([tape(s, "bias_mm") for s in rows]), np.array([tape(s, "bias_ci_mm") for s in rows])
    b.axvspan(-5, 5, color=GRID, alpha=0.6, zorder=0)
    b.errorbar(m, y, xerr=np.stack([m - ci[:, 0], ci[:, 1] - m]), fmt="o", color=BLUE, lw=2)
    b.axvline(0, color=AXIS, lw=1)
    b.set(xlabel="Mean DBH error (mm); grey band: H1 pass range", title="Mean error with 95% interval")
    for q in (a, b):
        q.grid(axis="y", visible=False)
    save(fig, "9_mismatch", "Errors that the pipeline has no model for (E9)", sample(res["E9"]).replace("per point", "per bar"))


def draw_all(res, read_rows):
    """Draw every figure whose experiment has results."""
    for need, draw, args in ((("E2",), error_budget, (res,)), (("E3",), by_distance, (res, read_rows)), (("E4",), pose_sweeps, (res,)),
                             (("E5",), coverage, (res, read_rows)), (("E6",), residual_range_error, (res,)), (("E7",), data_amount, (res,)),
                             (("E8",), headline, (res, read_rows)), (("E8",), plot_map, (res,)), (("E8", "E9"), mismatch, (res,))):
        if all(n in res for n in need):
            draw(*args)
