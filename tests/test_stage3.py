"""Checks of the pointing and pose-jump layers, walking patterns and the experiment runner."""
import numpy as np
import pytest

from experiments.run_experiment import expand, load_spec, plan_jobs
from forestsim.config import ROOT, Config
from forestsim.geometry import grid_directions
from forestsim.metrics import hectare_hours
from forestsim.pipeline.preprocess import to_world
from forestsim.plot_gen import make_plot
from forestsim.pose import estimate_pose, jump_shift
from forestsim.sensor import CleanScan, draw_device, measure, subray_directions
from forestsim.trajectory import make_trajectory

OFF = {f"layers.{k}": False for k in Config.load().data["layers"]}


def zone_angles(d):
    """Horizontal and vertical angle of each zone's middle, in degrees."""
    c = d.mean(1)
    return np.degrees(np.arctan2(c[:, 0], c[:, 2])), np.degrees(np.arctan2(c[:, 1], c[:, 2]))


def test_pointing_layer_changes_only_where_the_sensor_looks():
    cfg = Config.load({"layers.pointing": True})
    dev = draw_device(cfg, cfg.rng("dev", 1))
    assert not Config.load()["layers.pointing"]
    assert np.array_equal(subray_directions(Config.load(), dev), subray_directions(cfg))
    for real, nominal in zip(zone_angles(subray_directions(cfg, dev)), zone_angles(subray_directions(cfg))):
        slope, _ = np.polyfit(nominal, real, 1)
        assert slope - 1 == pytest.approx(dev.fov_scale, abs=2e-4)
        assert np.std(real - slope * nominal) == pytest.approx(0.05, rel=0.06)
    scales = [draw_device(cfg, cfg.rng("dev", i)).fov_scale for i in range(500)]
    assert max(np.abs(scales)) <= 0.005 and np.std(scales) == pytest.approx(0.005 / np.sqrt(3), rel=0.1)


def test_pipeline_keeps_nominal_directions_with_the_pointing_layer():
    out = []
    for on in (False, True):
        cfg = Config.load({**OFF, "layers.pointing": on})
        shape = (2, 54 * 42)
        scan = CleanScan(np.full(shape, 2.0), np.full(shape, np.nan), np.ones(shape), np.ones(shape))
        frames = measure(cfg, cfg.rng("m"), draw_device(cfg, cfg.rng("d")), scan)
        out.append(to_world(cfg, frames, np.isfinite(frames.range), np.stack([np.eye(3)] * 2), np.zeros((2, 3)))[0])
    assert np.array_equal(*out)
    assert np.allclose(out[0][:54 * 42], 2 * grid_directions(Config.load(), 1).reshape(-1, 3))


def test_pose_jumps_have_the_right_size_and_rate():
    cfg, t = Config.load(), np.linspace(0, 450, 4501)
    counts, sizes, steps = [], [], []
    for i in range(300):
        move = np.diff(jump_shift(cfg, cfg.rng("j", i), t), axis=0)
        size = np.linalg.norm(move, axis=1)
        counts.append((size > 0).sum())
        sizes += list(size[size > 0])
        steps.append(move[size > 0])
    assert np.mean(counts) == pytest.approx(10, rel=0.08)
    assert np.quantile(sizes, 0.01) >= 0.0499 and np.quantile(sizes, 0.98) <= 0.1001
    assert np.abs(np.vstack(steps).mean(0)).max() < 0.005       # no preferred direction


def test_pose_jumps_add_to_the_same_drift():
    base, jump = Config.load(), Config.load({"layers.pose_jumps": True})
    tj = make_trajectory(base, 0)
    a, b = (estimate_pose(c, c.rng("p"), tj.t, tj.rot, tj.pos) for c in (base, jump))
    assert not base["layers.pose_jumps"] and np.array_equal(a[0], b[0])
    size = np.linalg.norm(np.diff(b[1] - a[1], axis=0), axis=1)
    assert 0 < (size > 1e-9).sum() < 40


def test_finer_harmonics_keep_the_same_trees():
    a = make_plot(Config.load(), 0)
    b = make_plot(Config.load({"trunk.harmonic_orders": [3, 4, 5, 7, 9, 11]}), 0)
    assert [(t.x, t.y, t.nominal_dbh) for t in a] == [(t.x, t.y, t.nominal_dbh) for t in b]
    assert a[0].true_dbh != b[0].true_dbh


def test_switching_one_sensor_layer_leaves_the_others_unchanged():
    shape = (5, 54 * 42)
    scan = CleanScan(np.full(shape, 2.0), np.full(shape, np.nan), np.ones(shape), np.ones(shape))
    a, b = (measure(c, c.rng("m"), draw_device(c, c.rng("d")), scan).range
            for c in (Config.load({"layers.outliers": False}), Config.load({"layers.outliers": False, "layers.dropouts": False})))
    both = np.isfinite(a)
    assert np.array_equal(a[both], b[both]) and np.isfinite(b).all()


@pytest.mark.parametrize("over", [{}, {"pattern": "row_sides"}, {"pattern": "row_sides", "row_distance_m": 1.0},
                                  {"pattern": "one_side"}, {"pattern": "loops"}])
def test_walking_patterns_face_the_trees_and_avoid_them(over):
    cfg = Config.load({f"trajectory.{k}": v for k, v in over.items()})
    tj, trees = make_trajectory(cfg, 0), make_plot(cfg, 0)
    seen = np.zeros(len(trees), bool)
    for i, t in enumerate(trees):
        rel = np.array([t.x, t.y]) - tj.pos[:, :2]
        d = np.hypot(*rel.T)
        assert d.min() > t.nominal_dbh / 2 + 0.1
        ahead = (rel * tj.rot[:, :2, 2]).sum(1) / d
        seen[i] = ((d < 3.5) & (ahead > np.cos(np.radians(25)))).any()
    assert seen.all()
    assert 0.5 < hectare_hours(cfg) < 4


def test_every_experiment_expands_to_valid_configs():
    specs = sorted((ROOT / "configs" / "experiments").glob("E*.yaml"))
    assert [p.stem for p in specs] == [f"E{i}" for i in range(1, 10)]
    for p in specs:
        spec = load_spec(p)
        entries = expand(spec)
        assert entries and len({e.name for e in entries}) == len(entries), p.stem
    e9 = {e.name: Config.load(e.overrides) for e in expand(load_spec(specs[-1]))}
    assert len(e9) == 5 and all(sum((c["layers.heading_turn_random"], c["layers.pointing"], c["layers.pose_jumps"],
                                     len(c["trunk.harmonic_orders"]) > 3)) == (4 if n == "all together" else 1) for n, c in e9.items())


def test_identical_trials_are_run_only_once():
    entries = [e for i in (4, 8) for e in expand(load_spec(ROOT / "configs" / "experiments" / f"E{i}.yaml"))]
    planned = [d for job in plan_jobs(entries, done=lambda *_: False) for d, _, _ in job.runs]
    assert len(set(planned)) * 10 == len(planned)          # each configuration once for each of 10 plots
    assert len(set(planned)) < len(entries)


def fake(bias, within):
    return {"headline_vs_tape": {"bias_mm": bias, "within_5pct": within}}


def test_finished_walks_are_reused_for_smaller_counts(tmp_path, monkeypatch):
    from experiments import run_experiment as run
    monkeypatch.setattr(run, "TRIALS", tmp_path)
    for n in (5, 10):
        run.trial_file("abc", 1, n).write_text("x")
    assert run.find_trials("abc", 1, 3) == run.trial_file("abc", 1, 5)
    assert run.find_trials("abc", 1, 7) == run.trial_file("abc", 1, 10)
    assert run.find_trials("abc", 1, 11) is None and run.find_trials("abc", 10, 3) is None


def test_size_classes_and_walk_spread():
    from experiments.report import by_size, by_walk
    def tree(seed, true, est):
        return {"plot": 0, "seed": seed, "tree": 0, "false": False, "found": est is not None, "true_tape": true, "arc_deg": 300, "dbh": est}
    rows = [tree(0, 0.2, 0.2), tree(0, 0.3, 0.3), tree(1, 0.2, 0.25), tree(1, 0.4, 0.4), tree(1, 0.2, None)]
    size = by_size(rows)
    assert [c["trees"] for c in size.values()] == [3, 1, 1]
    assert size["under 27 cm"]["within_5pct"] == 0.5 and size["under 27 cm"]["detected"] == pytest.approx(2 / 3)
    assert by_walk(rows) == {"reach_90": 0.5, "median": 0.75, "worst": 0.5}


def test_tolerance_is_where_h1_stops_holding():
    from experiments.report import tolerance
    assert tolerance([(0, fake(0, 1.0)), (1, fake(0, 0.95)), (2, fake(0, 0.85))])[0] == pytest.approx(1.5)
    assert tolerance([(0, fake(0, 1.0)), (10, fake(-10, 1.0))])[0] == pytest.approx(5)
    assert tolerance([(50, fake(0, 1.0)), (10, fake(0, 0.8))])[0] == pytest.approx(30)        # falling values
    assert tolerance([(0, fake(0, 0.5)), (1, fake(0, 1.0))])[0] is None
    assert "up to 1" in tolerance([(0, fake(0, 1.0)), (1, fake(0, 0.9))])[1]


def test_report_uses_the_fixed_pass_marks():
    from experiments import report
    assert (report.MAX_BIAS_MM, report.MIN_WITHIN, report.MIN_SEEN, report.MAX_HOURS) == (5.0, 0.90, 0.95, 2.5)
    assert report.CFG["metrics.h1_tolerance"] == 0.05 and report.CFG["pipeline.min_arc_deg"] == 240


def summary(good, found=20, err=0.0, name="x"):
    """Stand-in summary from the number of good trees in each walk."""
    n = len(good)
    share, bias = sum(good) / (found * n), err
    return {"config": name, "label": "", "per_walk": {f"0-{i}": [found, g, err * found] for i, g in enumerate(good)},
            "headline_vs_tape": {"within_5pct": share, "bias_mm": bias, "within_5pct_ci": [share - 0.03, share + 0.03], "bias_ci_mm": [bias - 1, bias + 1]}}


def test_paired_change_removes_differences_between_walks():
    from experiments.report import paired_change
    base = [10, 20, 14, 19, 12, 20, 16, 11] * 3             # walks differ a lot
    d = paired_change(summary([g - 1 for g in base], err=2.0), summary(base))
    assert d["within"] == pytest.approx((-0.05,) * 3) and d["bias"] == pytest.approx((2.0,) * 3)
    mixed = paired_change(summary([g + (-1) ** i for i, g in enumerate(base)]), summary(base))["within"]
    assert mixed[1] < 0 < mixed[2]
    with pytest.raises(ValueError):
        paired_change(summary(base), summary(base[:5]))


def test_h2_limit_is_first_significant_drop_or_clear_failure():
    from experiments.report import h2_limit
    ref = summary([19] * 20)
    assert h2_limit([(0, ref), (1, ref), (2, summary([18] * 20)), (3, summary([5] * 20))], ref) == (2, 1, ["significant drop"])
    assert h2_limit([(0, ref), (1, summary([19] * 20, err=9.0))], ref) == (1, 0, ["H1 clearly fails"])
    assert h2_limit([(0, ref), (1, summary([20] * 20))], ref) == (None, 1, [])
    weak = summary([10] * 20)
    assert h2_limit([(0, weak)], weak) == (0, None, ["H1 clearly fails"])


def test_every_sweep_has_a_reference_that_differs_only_in_the_swept_setting():
    from experiments.report import reference
    for name in ("E3", "E4", "E6", "E7"):
        entries = [vars(e) for e in expand(load_spec(ROOT / "configs" / "experiments" / f"{name}.yaml"))]
        swept = [e for e in entries if e["param"]]
        assert len({e["seeds"] for e in entries}) == 1          # same walks everywhere
        for e in swept:
            ref = reference(swept, e["param"], e["label"])
            a, b = Config.load(e["overrides"]), Config.load(ref["overrides"])
            differ = {f"{s}.{k}" for s in a.data for k in a.data[s] if a[f"{s}.{k}"] != b[f"{s}.{k}"]}
            assert differ <= {e["param"]}, (name, e["name"], differ)


def test_pose_errors_are_the_same_whichever_other_layers_are_on():
    tj = make_trajectory(Config.load(), 0)

    def error(*layers, **over):
        cfg = Config.load({**OFF, **{f"layers.{k}": True for k in layers}, **{f"pose.{k}": v for k, v in over.items()}})
        return estimate_pose(cfg, cfg.rng("p"), tj.t, tj.rot, tj.pos)[1] - tj.pos
    drift, shake, jump = error("position_drift"), error("jitter"), error("pose_jumps")
    assert np.allclose(error("position_drift", "jitter", "pose_jumps"), drift + shake + jump)
    assert np.allclose(error("position_drift", drift_frac=0.02), 2 * drift)
    assert np.allclose(error("jitter", jitter_pos_m=0.004), 2 * shake)
    turn = error("heading_drift", "heading_turn_random")
    assert np.allclose(error("heading_drift", "heading_turn_random", "pose_jumps"), turn + jump)
