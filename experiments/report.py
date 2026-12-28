"""Turn experiment results into summaries, figures and results/SUMMARY.md.

Run: python -m experiments.report
Reads results/<id>/trees.csv, so it can be repeated at any time. Experiments without results are skipped.
"""
import csv
import json

import numpy as np

from forestsim.config import ROOT, Config
from forestsim.metrics import hectare_hours, summarise

from .run_experiment import PLOTS, expand, load_spec

RESULTS = ROOT / "results"
IDS = tuple(f"E{i}" for i in range(1, 10))
CFG = Config.load()
# Pass marks of plan section 2.1. Fixed before the experiments; never change them here.
MAX_BIAS_MM, MIN_WITHIN, MIN_SEEN, MAX_HOURS = 5.0, 0.90, 0.95, 2.5

SIZES = ((0, 0.27, "under 27 cm"), (0.27, 0.33, "27 to 33 cm"), (0.33, 9, "over 33 cm"))


def read_rows(name):
    """Per-tree rows of an experiment, grouped by configuration, with lengths in metres."""
    groups = {}
    with open(RESULTS / name / "trees.csv", newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            row = {k: r[k] for k in ("config", "label", "param", "value")}
            row.update({k: int(r[k]) for k in ("plot", "seed", "tree")}, found=r["found"] == "1", false=r["false"] == "1")
            for k, v in r.items():
                if v and k.endswith("_mm"):
                    row[k[:-3]] = float(v) / 1e3
            if r["arc_deg"]:
                row.update(arc_deg=float(r["arc_deg"]), points=float(r["points"]), mean_range=float(r["mean_range_m"]))
            groups.setdefault((r["config"], r["label"]), []).append(row)
    return groups


def h1_passes(s):
    """H1 on a summary: mean bias and share of measured trees within 5% of the tape diameter."""
    h = s.get("headline_vs_tape")
    return bool(h and abs(h["bias_mm"]) <= MAX_BIAS_MM and h["within_5pct"] >= MIN_WITHIN)


def summarise_group(e, rows):
    """Everything reported about one configuration ``e`` from its per-tree rows."""
    found = [r for r in rows if r["found"]]
    s = summarise(CFG, rows)
    return {"config": e.name, "label": e.label, "param": e.param, "value": e.value, "walks": len({(r["plot"], r["seed"]) for r in rows}),
            "distinct_trees": len({(r["plot"], r["tree"]) for r in rows if not r["false"]}),
            "points_median": float(np.median([r["points"] for r in found])) if found else 0.0,
            "hours_per_ha": hectare_hours(Config.load(e.overrides)), "h1": h1_passes(s), **s, "by_size": by_size(rows), "by_walk": by_walk(rows), "per_walk": per_walk(rows)}


def summarise_experiment(name):
    """List of summaries, one per configuration, also written to results/<id>/summary.json."""
    entries = {(e.name, e.label): e for e in expand(load_spec(ROOT / "configs" / "experiments" / f"{name}.yaml"))}
    out = [summarise_group(entries[key], rows) for key, rows in read_rows(name).items()]
    (RESULTS / name / "summary.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    return out


def first_walks_of_e8(seeds):
    """E8 limited to the first walks of each plot, which are the ones that smaller experiments used."""
    rows = next(iter(read_rows("E8").values()))
    base = expand(load_spec(ROOT / "configs" / "experiments" / "E8.yaml"))[0]
    return {**summarise_group(base, [r for r in rows if r["seed"] < seeds]), "config": "E8: full realistic, same walks"}


def tolerance(points):
    """Where H1 stops holding along a sweep. Returns ``(value or None, sentence)``.

    ``points`` are (x, summary) from the easiest to the hardest setting. The crossing lies between the last
    setting that passes and the first that fails, found by a straight line through both.
    """
    if not h1_passes(points[0][1]):
        return None, f"H1 already fails at {points[0][0]:g}, the easiest setting tested"
    for (x0, a), (x1, b) in zip(points, points[1:]):
        if h1_passes(b):
            continue
        cross = [x1]
        for get, limit in ((lambda s: abs(s["headline_vs_tape"]["bias_mm"]), MAX_BIAS_MM),
                           (lambda s: -s["headline_vs_tape"]["within_5pct"], -MIN_WITHIN)):
            if "headline_vs_tape" in b and get(b) > limit:
                cross.append(x0 + (x1 - x0) * (limit - get(a)) / (get(b) - get(a)))
        x = min(cross, key=lambda v: abs(v - x0))
        return x, f"about {x:.3g} (H1 holds at {x0:g} and fails at {x1:g})"
    return None, f"H1 holds up to {points[-1][0]:g}, the hardest setting tested"


def sweep(summaries, param, label=""):
    """(value, summary) pairs of one sweep in increasing order."""
    return sorted(((s["value"], s) for s in summaries if s["param"] == param and s["label"] == label), key=lambda p: p[0])


def table(rows, head):
    return "\n".join(["| " + " | ".join(head) + " |", "| " + " | ".join(["---"] * len(head)) + " |",
                      *("| " + " | ".join(map(str, r)) + " |" for r in rows)])


def result_cells(s):
    """Standard columns: bias with interval, RMSE, share within 5%, detection, false, arc."""
    h = s.get("headline_vs_tape")
    if not h:
        return ["-"] * 3 + [f"{s['detected']:.1%}", s["false"], "-", "no"]
    ci = h["bias_ci_mm"]
    return [f"{h['bias_mm']:+.1f}" + (f" ({ci[0]:+.1f} to {ci[1]:+.1f})" if ci else ""), f"{h['rmse_mm']:.1f}", f"{h['within_5pct']:.1%}",
            f"{s['detected']:.1%}", s["false"], f"{s['arc_ok']:.1%}", "yes" if s["h1"] else "**no**"]


COLUMNS = ["Mean bias, mm (95% CI)", "RMSE, mm", "Within ±5%", "Detected", "False trees", "Arc ≥ 240°", "H1 holds"]


def result_table(summaries, first="Configuration", name=lambda s: s["config"]):
    return table([[name(s), *result_cells(s)] for s in summaries], [first, *COLUMNS])


def mark(ok):
    return "**PASS**" if ok else "**FAIL**"


def headline_section(s):
    h, ci = s["headline_vs_tape"], s["headline_vs_tape"]["bias_ci_mm"]
    area, wi = s["headline_vs_area"], h["within_5pct_ci"]
    every = h["within_5pct"] * s["detected"]
    rows = [["H1 accuracy", "mean bias within ±5 mm", f"{h['bias_mm']:+.1f} mm (95% CI {ci[0]:+.1f} to {ci[1]:+.1f})", mark(abs(h["bias_mm"]) <= MAX_BIAS_MM)],
            ["H1 accuracy", "at least 90% of trees within ±5%", f"{h['within_5pct']:.1%} of measured trees (95% CI {wi[0]:.1%} to {wi[1]:.1%}); {every:.1%} of all trees", mark(h["within_5pct"] >= MIN_WITHIN)],
            ["H3 coverage", "at least 95% of trees detected and measured", f"{s['detected']:.1%}, with {s['false']} false trees", mark(s["detected"] >= MIN_SEEN)],
            ["H3 coverage", "arc of at least 240° for at least 95% of trees", f"{s['arc_ok']:.1%}", mark(s["arc_ok"] >= MIN_SEEN)],
            ["H4 efficiency", "at most 2.5 h of walking per hectare", f"{s['hours_per_ha']:.2f} h", mark(s["hours_per_ha"] <= MAX_HOURS)]]
    narrow = "\n\n**The 90% mark lies inside the confidence interval, so this result is too close to call with certainty.**" if wi[0] < MIN_WITHIN <= wi[1] else ""
    return ("## Headline: full realistic simulation (E8)\n\n" + table(rows, ["Claim", "Pass mark", "Result", "Verdict"]) + narrow +
            f"\n\nSample: {s['walks']} walks through {PLOTS} plots, {s['trees']} tree measurements of {s['distinct_trees']} different trees. "
            f"RMSE {h['rmse_mm']:.1f} mm, median absolute error {h['median_abs_mm']:.1f} mm. The confidence intervals resample whole plots, "
            "because walks through the same plot are not independent.\n\n"
            f"Truth is the tape diameter (girth/π). Against the diameter from cross-sectional area, bias is {area['bias_mm']:+.1f} mm and "
            f"{area['within_5pct']:.1%} are within ±5%.\n")


def within(r):
    """True if a measured tree is within 5% of its tape diameter."""
    return abs(r["dbh"] / r["true_tape"] - 1) <= CFG["metrics.h1_tolerance"]


def by_size(rows):
    """Results per class of true DBH."""
    out = {}
    for lo, hi, name in SIZES:
        real = [r for r in rows if not r["false"] and lo <= r["true_tape"] < hi]
        g = [r for r in real if r["found"]]
        err = np.array([r["dbh"] - r["true_tape"] for r in g])
        out[name] = {"trees": len(real), "distinct_trees": len({(r["plot"], r["tree"]) for r in real}), "detected": len(g) / len(real),
                     **({"bias_mm": 1e3 * err.mean(), "rmse_mm": 1e3 * float(np.sqrt((err ** 2).mean())), "within_5pct": float(np.mean([within(r) for r in g])),
                         "arc_ok": sum(r["arc_deg"] >= CFG["pipeline.min_arc_deg"] for r in g) / len(real)} if g else {})}
    return out


def by_walk(rows):
    """How much single walks differ: share of measured trees within 5%, for every walk."""
    walks = {}
    for r in rows:
        if not r["false"]:
            walks.setdefault((r["plot"], r["seed"]), []).extend([within(r)] if r["found"] else [])
    share = np.array([np.mean(v) if v else 0.0 for v in walks.values()])
    return {"reach_90": float(np.mean(share >= MIN_WITHIN)), "median": float(np.median(share)), "worst": float(share.min())}


def size_section(s):
    """E8 by tree size, and how much single walks differ."""
    rows = [[name, c["trees"], f"{c['bias_mm']:+.1f}", f"{c['rmse_mm']:.1f}", f"{c['within_5pct']:.1%}", f"{c['arc_ok']:.1%}"] for name, c in s["by_size"].items()]
    w = s["by_walk"]
    return ("### By tree size (E8)\n\n" + table(rows, ["True DBH", "Measurements", "Mean bias, mm", "RMSE, mm", "Within ±5%", "Arc ≥ 240°"]) +
            f"\n\nThe pass marks are judged over all walks together. Taken one by one, {w['reach_90']:.0%} of walks reach 90% of trees within ±5%; "
            f"the worst walk reaches {w['worst']:.0%}.\n")


def split_tables(summaries, first, name):
    """Accuracy by tree size and by walk, then detection, coverage and bias by tree size."""
    names = [n for _, _, n in SIZES]

    def cells(s, key, form):
        return [form.format(s["by_size"][n][key]) if key in s["by_size"][n] else "-" for n in names]
    a = [[name(s), *cells(s, "within_5pct", "{:.1%}"), *(f"{s['by_walk'][k]:.0%}" for k in ("reach_90", "median", "worst"))] for s in summaries]
    b = [[name(s), *cells(s, "detected", "{:.0%}"), *cells(s, "arc_ok", "{:.0%}"), *cells(s, "bias_mm", "{:+.1f}")] for s in summaries]
    return ("Trees within ±5%, by true DBH, and the spread between single walks:\n\n" +
            table(a, [first, *names, "Walks reaching 90%", "Median walk", "Worst walk"]) +
            "\n\nDetection, coverage and mean error by true DBH:\n\n" +
            table(b, [first, *(f"{t}, {n}" for t in ("Detected", "Arc ≥ 240°", "Bias mm") for n in names)]) +
            f"\n\n{summaries[0]['walks']} walks per row. Trees measured in them: " +
            ", ".join(f"{c['trees']} {n} ({c['distinct_trees']} different)" for n, c in summaries[0]["by_size"].items()) + ".\n")


def per_walk(rows):
    """For every walk ("plot-walk"): trees measured, trees within 5%, and the sum of their errors in mm."""
    out = {}
    for r in rows:
        if not r["false"]:
            w = out.setdefault(f"{r['plot']}-{r['seed']}", [0, 0, 0.0])
            if r["found"]:
                w[0], w[1], w[2] = w[0] + 1, w[1] + int(within(r)), w[2] + 1e3 * (r["dbh"] - r["true_tape"])
    return out


def paired_change(s, ref):
    """Change from ``ref`` to ``s`` on the same walks, with a 95% interval from resampling walks.

    Returns ``within`` and ``bias``, each as (change, low, high): a share and mm. None if nothing was measured.
    """
    missing = set(s["per_walk"]) - set(ref["per_walk"])
    if missing:
        raise ValueError(f"{s['config']} has walks that the reference lacks: {sorted(missing)[:3]}")
    keys = sorted(s["per_walk"])
    a, b = (np.array([q["per_walk"][k] for k in keys], float) for q in (s, ref))
    if not a[:, 0].sum() or not b[:, 0].sum():
        return None
    pick = CFG.rng("paired").integers(0, len(keys), (CFG["metrics.bootstrap_samples"], len(keys)))
    out = {}
    for name, col in (("within", 1), ("bias", 2)):
        change = a[:, col].sum() / a[:, 0].sum() - b[:, col].sum() / b[:, 0].sum()
        with np.errstate(invalid="ignore", divide="ignore"):
            boot = a[pick, col].sum(1) / a[pick, 0].sum(1) - b[pick, col].sum(1) / b[pick, 0].sum(1)
        out[name] = (float(change), *(float(v) for v in np.nanquantile(boot, [0.025, 0.975])))
    return out


def reference(summaries, param, label=""):
    """The setting of a sweep where the swept parameter has its default value and all else is equal."""
    same = [s for s in summaries if s["label"] == label and s["param"]]
    # The scale sweep starts at its default of 0 through the first point of the offset sweep.
    return next(s for want in (param, "sensor.extra_offset_m") for s in same if s["param"] == want and s["value"] == CFG[want])


def clearly_fails(s):
    """True if H1 fails even with the uncertainty in its favour."""
    h = s.get("headline_vs_tape")
    return not h or h["within_5pct_ci"][1] < MIN_WITHIN or h["bias_ci_mm"][0] > MAX_BIAS_MM or h["bias_ci_mm"][1] < -MAX_BIAS_MM


def failure_reasons(s, ref):
    """Why a setting counts as failing for H2: a list, empty if it does not fail."""
    d = paired_change(s, ref)
    return ["significant drop"] * (d is None or d["within"][2] < 0) + ["H1 clearly fails"] * clearly_fails(s)


def h2_limit(points, ref):
    """First failing setting going from easy to hard. Returns ``(limit, last setting that holds, reasons)``."""
    last = None
    for x, s in points:
        why = failure_reasons(s, ref)
        if why:
            return x, last, why
        last = x
    return None, last, []


def h2_sweeps(res):
    """All sweeps used for H2: (title, unit, conditions, points from easy to hard, reference)."""
    out = []

    def add(name, title, unit, param, scale=1.0, label="", note="", key=None, pick=lambda x: True, falling=False):
        if name not in res:
            return
        ref, pts = reference(res[name], param, label), sweep(res[name], param, label)
        if ref["param"] != param:
            pts = [(CFG[param], ref)] + pts
        pts = [(round(x * scale, 6) if key is None else s[key], s) for x, s in pts if pick(x)]
        out.append((title, unit, note, sorted(pts, key=lambda q: -q[0] if falling else q[0]), ref))
    for label in ("alignment on", "alignment off"):
        add("E4", "Position drift", "% of distance", "pose.drift_frac", 100, label, label)
        add("E4", "Position jitter", "mm", "pose.jitter_pos_m", 1e3, label, label)
        add("E4", "Gyro bias", "deg/s", "pose.gyro_bias_std_deg_s", 1, label, label)
    for label in ("normal walk", "perfect pose, alignment off"):
        add("E6", "Remaining range offset", "mm", "sensor.extra_offset_m", 1e3, label, label)
        add("E6", "Range scale error", "%", "sensor.extra_scale", 100, label, label)
    here = CFG["trajectory.row_distance_m"]
    add("E3", "Distance from the row, going farther", "m", "trajectory.row_distance_m", note="both sides walked", pick=lambda x: x >= here)
    add("E3", "Distance from the row, going closer", "m", "trajectory.row_distance_m", note="both sides walked", pick=lambda x: x <= here, falling=True)
    add("E7", "Points per tree in the slice (median)", "points", "trajectory.frame_decimation", note="fewer frames used", key="points_median", falling=True)
    add("E7", "Walking speed", "m/s", "trajectory.speed_m_s")
    return out


def change_cells(s, ref):
    """Paired change in the share within 5% (percentage points) and in bias (mm), as text."""
    if set(s["per_walk"]) == set(ref["per_walk"]) and s["config"] == ref["config"] and s["label"] == ref["label"]:
        return ["reference", "reference"]
    d = paired_change(s, ref)
    if d is None:
        return ["-", "-"]
    w, b = [100 * v for v in d["within"]], d["bias"]
    return [f"{w[0]:+.1f} ({w[1]:+.1f} to {w[2]:+.1f})", f"{b[0]:+.1f} ({b[1]:+.1f} to {b[2]:+.1f})"]


CHANGES = ["Change in within ±5%, points (95% CI)", "Change in bias, mm (95% CI)"]


def paired_table(summaries, ref, first="Configuration"):
    """Paired changes of whole configurations against the default case."""
    return table([[s["config"], *change_cells(s, ref)] for s in summaries], [first, *CHANGES])


def tolerance_section(res):
    """H2: limits, then every sweep point with its paired change."""
    sweeps = h2_sweeps(res)
    if not sweeps:
        return ""
    rows, detail = [], []
    for title, unit, note, pts, ref in sweeps:
        limit, last, why = h2_limit(pts, ref)
        rows.append([f"{title}, {unit}", f"**{limit:g}**" if limit is not None else "none found", "none" if last is None else f"{last:g}",
                     " and ".join(why) or "-", tolerance(pts)[1], note])
        body = []
        for x, s in pts:
            h = s.get("headline_vs_tape")
            cells = [f"{h['within_5pct']:.1%} ({h['within_5pct_ci'][0]:.1%} to {h['within_5pct_ci'][1]:.1%})", f"{h['bias_mm']:+.1f}"] if h else ["-", "-"]
            body.append([f"{x:g}", *cells, "yes" if s["h1"] else "**no**", *change_cells(s, ref), " and ".join(failure_reasons(s, ref)) or "holds"])
        detail.append(f"**{title}, {unit}" + (f" ({note})" if note else "") + f"**, {pts[0][1]['walks']} walks per setting\n\n" +
                      table(body, ["Setting", "Within ±5% (95% CI)", "Bias, mm", "Meets both H1 marks", *CHANGES, "H2 verdict"]))
    return ("## Tolerances (H2)\n\n"
            "**H2 limit:** the first setting, going from easy to hard, where the share of trees within ±5% drops significantly from the default on the same walks "
            "(the whole 95% interval is below zero), or where H1 clearly fails (the whole 95% interval misses a pass mark). "
            "The rule was fixed before the results of E3, E4, E6 and E7 were seen.\n\n" +
            table(rows, ["Quantity", "H2 limit", "Last setting that holds", "Reason", "Compared with the pass marks only", "Conditions"]) +
            "\n\n- The reference is the same case with the swept setting at its default value, on the same plots and walks. It is marked \"reference\" below.\n"
            "- Intervals of paired changes resample walks. They describe these 10 plots. Intervals of absolute values resample plots, so they also cover differences between plots.\n"
            "- A significant drop can be small: a setting may still meet the pass marks and already be the limit. Among this many settings, one or two could look significant by chance.\n"
            "- In E3 and E7 the route or the number of frames changes, so sensor noise and tracking errors cannot be identical between settings. Trees, sensor and calibration are.\n\n"
            "### Every setting, compared with the default on the same walks\n\n" + "\n\n".join(detail) + "\n")


def mismatch_section(res):
    base = [{**res["E8"][0], "config": "E8: full realistic, all walks"}, res["E8 paired"]]
    return ("## Model mismatch (E9), next to E8\n\n" + result_table([*base, *res["E9"]]) +
            f"\n\nE8 used {base[0]['walks']} walks and each case of E9 {res['E9'][0]['walks']}. Compare E9 with the second row: it has the same plots, walks, sensors and tracking errors. Only the small random range noise differs, in the cases that change what the sensor sees (trunk shape, zone directions).\n\n" +
            paired_table(res["E9"], res["E8 paired"], "Change from E8 on the same walks") +
            "\n\n**Why this matters.** The alignment step describes trunks and drift with the same kind of formulas that the simulator uses to create them "
            "(smooth outlines with a few harmonics, slowly growing drift, a gyro scale error). Results could therefore look better than they would on real "
            "data. E9 adds errors that the pipeline has no model for. The gap between E8 and E9 shows how much the headline depends on that match. "
            "It only covers the mismatches we thought of, so a field test is still needed.\n")


def assumed_list():
    """Physical parameters that still have an assumed value."""
    return [f"`{sec}.{k}` = {p['value']} {p['unit']}".rstrip(" -") for sec, items in CFG.data.items() if sec != "layers"
            for k, p in items.items() if p["source"] == "assumed" and p.get("role") != "choice"]


def write_summary(res):
    parts = ["# ForestSim results\n\nGenerated by `python -m experiments.report`; do not edit. Comments by the team are in `results/NOTES.md` and are copied in below.\n"]
    if "E8" in res:
        parts += [headline_section(res["E8"][0]), size_section(res["E8"][0])]
    notes = RESULTS / "NOTES.md"
    if notes.exists():
        parts.append(notes.read_text(encoding="utf-8").strip() + "\n")
    if {"E8", "E9"} <= set(res):
        parts.append(mismatch_section(res))
    parts.append(tolerance_section(res))
    if "E6" in res:
        parts.append("## Is calibration needed? (E6)\n\n" + result_table([s for s in res["E6"] if not s["param"]]) +
                     ("\n\n" + paired_table([s for s in res["E6"] if not s["param"]], res["E8"][0], "Change from E8 on the same walks") if "E8" in res else "") + "\n")
    if "E5" in res:
        parts.append("## Walking pattern (E5)\n\n" + table([[s["config"], f"{s['hours_per_ha']:.2f}", *result_cells(s)] for s in res["E5"]],
                                                           ["Pattern", "Hours per hectare", *COLUMNS]) + "\n\n" + split_tables(res["E5"], "Pattern", lambda s: s["config"]) +
                     ("\n" + paired_table(res["E5"], res["E8"][0], "Change from E8 on the same walks") + "\n" if "E8" in res else ""))
    if "E1" in res:
        parts.append("## Ideal sensor and pose (E1)\n\n" + result_table(res["E1"]) + "\n")
    if "E2" in res:
        parts.append("## One error at a time (E2)\n\n" + result_table(res["E2"]) + "\n")
    for name, title in (("E3", "Distance sweep"), ("E4", "Pose error sweeps"), ("E6", "Range error sweeps"), ("E7", "Amount of data")):
        if name in res:
            rows = [s for s in res[name] if s["param"]]
            parts.append(f"## {title} ({name})\n\n" + result_table(rows, "Setting", lambda s: f"{s['param']} = {s['value']:g}" + (f", {s['label']}" if s["label"] else "") +
                                                                   (f" ({s['points_median']:.0f} points)" if name == "E7" else "")) + "\n" +
                         ("\n" + split_tables(rows, "Distance, m", lambda s: f"{s['value']:g}") if name == "E3" else ""))
    missing = [i for i in IDS if i not in res]
    parts.append("## Conditions and limits\n\n"
                 f"- Walks per configuration, spread over {PLOTS} plots: " +
                 "; ".join(f"{n} {'/'.join(str(w) for w in sorted({s['walks'] for s in res[n]}, reverse=True))}" for n in IDS if n in res) + ".\n"
                 f"- Every {CFG['trajectory.frame_decimation']}rd frame used, "
                 f"{CFG['sensor.subrays']} × {CFG['sensor.subrays']} sub-rays per zone, range rule `{CFG['sensor.range_rule']}` unless a table says otherwise.\n"
                 "- E1 and the cases of E2 without any randomness use one walk per plot, because repeated walks would be identical.\n"
                 "- \"Within ±5%\" counts measured trees. Missed trees are shown under \"Detected\".\n"
                 "- The simulation does not show real outdoor range on dark or wet bark, real ARCore drift under a canopy, or how people really scan. "
                 "Undergrowth, branches and people in view are not simulated.\n"
                 + (f"- Not run yet: {', '.join(missing)}.\n" if missing else "") +
                 "\n**Assumed physical values, to be replaced by measurements:** " + "; ".join(assumed_list()) + ".\n")
    (RESULTS / "SUMMARY.md").write_text("\n".join(p for p in parts if p), encoding="utf-8")


def main():
    from . import figures
    res = {n: summarise_experiment(n) for n in IDS if (RESULTS / n / "trees.csv").exists()}
    if {"E8", "E9"} <= set(res):
        res["E8 paired"] = first_walks_of_e8(res["E9"][0]["walks"] // PLOTS)
    write_summary(res)
    figures.draw_all(res, read_rows)
    print("Written: results/SUMMARY.md and results/figures/ for", ", ".join(n for n in IDS if n in res) or "no experiments")


if __name__ == "__main__":
    main()
