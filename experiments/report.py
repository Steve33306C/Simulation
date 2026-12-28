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
    return bool(h) and abs(h["bias_mm"]) <= MAX_BIAS_MM and h["within_5pct"] >= MIN_WITHIN


def summarise_experiment(name):
    """List of summaries, one per configuration, also written to results/<id>/summary.json."""
    entries = {(e.name, e.label): e for e in expand(load_spec(ROOT / "configs" / "experiments" / f"{name}.yaml"))}
    out = []
    for key, rows in read_rows(name).items():
        e, found = entries[key], [r for r in rows if r["found"]]
        s = summarise(CFG, rows)
        s = {"config": e.name, "label": e.label, "param": e.param, "value": e.value, "walks": len({(r["plot"], r["seed"]) for r in rows}),
             "distinct_trees": len({(r["plot"], r["tree"]) for r in rows if not r["false"]}),
             "points_median": float(np.median([r["points"] for r in found])) if found else 0.0,
             "hours_per_ha": hectare_hours(Config.load(e.overrides)), "h1": h1_passes(s), **s}
        out.append(s)
    (RESULTS / name / "summary.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    return out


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


def size_section(rows):
    """E8 by tree size, and how much single walks differ."""
    found, out = [r for r in rows if r["found"]], []
    for lo, hi, name in ((0, 0.27, "under 27 cm"), (0.27, 0.33, "27 to 33 cm"), (0.33, 9, "over 33 cm")):
        g = [r for r in found if lo <= r["true_tape"] < hi]
        err = np.array([r["dbh"] - r["true_tape"] for r in g])
        ok = np.mean([abs(r["dbh"] / r["true_tape"] - 1) <= CFG["metrics.h1_tolerance"] for r in g])
        out.append([name, len(g), f"{1e3 * err.mean():+.1f}", f"{1e3 * np.sqrt((err ** 2).mean()):.1f}", f"{ok:.1%}",
                    f"{np.mean([r['arc_deg'] >= CFG['pipeline.min_arc_deg'] for r in g]):.1%}"])
    walks = {}
    for r in found:
        walks.setdefault((r["plot"], r["seed"]), []).append(abs(r["dbh"] / r["true_tape"] - 1) <= CFG["metrics.h1_tolerance"])
    share = np.array([np.mean(v) for v in walks.values()])
    return ("### By tree size (E8)\n\n" + table(out, ["True DBH", "Measurements", "Mean bias, mm", "RMSE, mm", "Within ±5%", "Arc ≥ 240°"]) +
            f"\n\nThe pass marks are judged over all walks together. Taken one by one, {np.mean(share >= MIN_WITHIN):.0%} of walks reach 90% of trees within ±5%; "
            f"the worst walk reaches {share.min():.0%}.\n")


def tolerance_section(res):
    """H2 table from the sweeps that exist."""
    rows, on = [], "alignment on"

    def add(what, points, scale=1.0, unit="", note=""):
        if points:
            rows.append([what, tolerance([(x * scale, s) for x, s in points])[1] + unit, note])
    if "E4" in res:
        add("Position drift, % of distance walked", sweep(res["E4"], "pose.drift_frac", on), 100, "", "alignment on, all other errors at default")
        add("Position drift, % of distance walked", sweep(res["E4"], "pose.drift_frac", "alignment off"), 100, "", "alignment off")
        add("Position jitter, mm", sweep(res["E4"], "pose.jitter_pos_m", on), 1e3, "", "alignment on")
        add("Gyro bias, deg/s", sweep(res["E4"], "pose.gyro_bias_std_deg_s", on), 1, "", "alignment on")
    if "E6" in res:
        for label in ("normal walk", "perfect pose, alignment off"):
            zero = sweep(res["E6"], "sensor.extra_offset_m", label)
            add("Remaining range offset, mm", zero, 1e3, "", label)
            add("Range scale error, %", zero[:1] + sweep(res["E6"], "sensor.extra_scale", label), 100, "", label)
    if "E3" in res:
        pts = sweep(res["E3"], "trajectory.row_distance_m")
        add("Largest distance from the row, m", pts, 1, "", "both sides of each row walked")
    if "E7" in res:
        few = sorted(((s["points_median"], s) for _, s in sweep(res["E7"], "trajectory.frame_decimation")), key=lambda p: -p[0])
        add("Fewest points per tree in the slice (median)", few, 1, "", "found by using fewer frames")
        add("Walking speed, m/s", sweep(res["E7"], "trajectory.speed_m_s"), 1, "", "")
    return "## Tolerances (H2)\n\nThe largest error (or least data) at which H1 still holds.\n\n" + table(rows, ["Quantity", "Limit", "Conditions"]) + "\n" if rows else ""


def mismatch_section(res):
    base = res["E8"][0]
    return ("## Model mismatch (E9), next to E8\n\n" + result_table([{**base, "config": "E8: full realistic"}, *res["E9"]]) +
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
        parts += [headline_section(res["E8"][0]), size_section(next(iter(read_rows("E8").values())))]
    notes = RESULTS / "NOTES.md"
    if notes.exists():
        parts.append(notes.read_text(encoding="utf-8").strip() + "\n")
    if {"E8", "E9"} <= set(res):
        parts.append(mismatch_section(res))
    parts.append(tolerance_section(res))
    if "E6" in res:
        parts.append("## Is calibration needed? (E6)\n\n" + result_table([s for s in res["E6"] if not s["param"]]) + "\n")
    if "E5" in res:
        parts.append("## Walking pattern (E5)\n\n" + table([[s["config"], f"{s['hours_per_ha']:.2f}", *result_cells(s)] for s in res["E5"]],
                                                           ["Pattern", "Hours per hectare", *COLUMNS]) + "\n")
    if "E1" in res:
        parts.append("## Ideal sensor and pose (E1)\n\n" + result_table(res["E1"]) + "\n")
    if "E2" in res:
        parts.append("## One error at a time (E2)\n\n" + result_table(res["E2"]) + "\n")
    for name, title in (("E3", "Distance sweep"), ("E4", "Pose error sweeps"), ("E6", "Range error sweeps"), ("E7", "Amount of data")):
        if name in res:
            rows = [s for s in res[name] if s["param"]]
            parts.append(f"## {title} ({name})\n\n" + result_table(rows, "Setting", lambda s: f"{s['param']} = {s['value']:g}" + (f", {s['label']}" if s["label"] else "") +
                                                                   (f" ({s['points_median']:.0f} points)" if name == "E7" else "")) + "\n")
    missing = [i for i in IDS if i not in res]
    parts.append("## Conditions and limits\n\n"
                 f"- Unless a table says otherwise: {PLOTS} plots × 10 walks per configuration, every {CFG['trajectory.frame_decimation']}rd frame used, "
                 f"{CFG['sensor.subrays']} × {CFG['sensor.subrays']} sub-rays per zone, range rule `{CFG['sensor.range_rule']}`.\n"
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
    write_summary(res)
    figures.draw_all(res, read_rows)
    print("Written: results/SUMMARY.md and results/figures/ for", ", ".join(res) or "no experiments")


if __name__ == "__main__":
    main()
