"""Checks of calibration, registration, metrics and experiment settings."""
import numpy as np
import pytest
import yaml

from forestsim.calibration import Calibration, apply_calibration, calibrate
from forestsim.config import ROOT, Config
from forestsim.device import SensorFrames
from forestsim.metrics import hectare_hours, match, per_tree, summarise
from forestsim.pipeline.run import MeasuredTree, measure_trees
from forestsim.plot_gen import make_plot, make_tree
from forestsim.raycache import cast_scan
from forestsim.sensor import Device, draw_device
from forestsim.simulate import make_device_output
from forestsim.trajectory import make_trajectory


def test_calibration_recovers_known_offset_and_scale():
    off = {f"layers.{k}": False for k in Config.load().data["layers"]}
    cfg = Config.load({**off, "layers.range_bias": True, "calibration.placement_std_m": 0.0})
    dev = Device(np.zeros(54 * 42), 0.004, -0.003)
    cal = calibrate(cfg, cfg.rng("c"), dev)
    r = np.array([1.0, 2.0, 3.0])
    assert np.allclose(r * (1 + cal.scale) + cal.offset, r * (1 + dev.scale) + dev.offset, atol=3e-4)


def test_calibration_with_all_errors_leaves_a_small_residual():
    cfg, r = Config.load(), np.array([1.0, 2.0, 3.0])
    left = []
    for i in range(6):
        dev = draw_device(cfg, cfg.rng("cd", i))
        cal = calibrate(cfg, cfg.rng("cc", i), dev)
        measured = SensorFrames(r * (1 + dev.scale) + dev.offset, *(np.zeros(3),) * 3)
        left.append(apply_calibration(measured, cal).range - r)
    rms = np.sqrt(np.mean(np.square(left)))
    assert 0 < rms < 0.0015


@pytest.fixture(scope="module")
def small_walk():
    """All errors on, in a small block of 2 rows x 3 trees."""
    cfg = Config.load({"plot.rows": 2, "plot.trees_per_row": 3, "plot.missing_prob": 0.0})
    trees, traj = make_plot(cfg, 100), make_trajectory(cfg, 100)
    out, _ = make_device_output(cfg, trees, traj, cast_scan(cfg, trees, traj)[0], 100, 0)
    return cfg, out, trees


def test_registration_repairs_drift(small_walk):
    cfg, out, trees = small_walk
    on = summarise(cfg, per_tree(cfg, measure_trees(cfg, out), trees))
    raw = cfg.override({"pipeline.registration": False})
    off = summarise(cfg, per_tree(cfg, measure_trees(raw, out), trees))
    assert on["detected"] == 1 and on["false"] == 0
    assert on["B_vs_tape"]["rmse_mm"] < 20
    assert off["B_vs_tape"]["rmse_mm"] > on["B_vs_tape"]["rmse_mm"] or off["false"] > 0


def test_pipeline_is_reproducible(small_walk):
    cfg, out, _ = small_walk
    assert measure_trees(cfg, out) == measure_trees(cfg, out)


def fake(x, y, dbh):
    return MeasuredTree(x, y, dbh, dbh, dbh, False, 300.0, 100, 2.5)


def test_metrics_count_errors_misses_and_false_trees():
    cfg = Config.load()
    trees = [make_tree(cfg, cfg.rng("m", i), i, 5.8 * (i % 3), 5.8 * (i // 3), 0.3) for i in range(6)]
    a = np.radians(2.0)                     # the phone's map is turned and shifted; DBH is 3 mm too large
    rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    found = [fake(*(rot @ [t.x, t.y] + [0.8, -0.6]), t.true_dbh + 0.003) for t in trees[1:]] + [fake(30.0, 30.0, 0.3)]
    assert sorted(match(cfg, found, trees)) == [(i, i + 1) for i in range(5)]
    s = summarise(cfg, per_tree(cfg, found, trees))
    assert s["detected"] == pytest.approx(5 / 6) and s["false"] == 1
    assert s["A_vs_tape"]["bias_mm"] == pytest.approx(3) and s["B_vs_area"]["bias_mm"] >= 3
    assert summarise(cfg, per_tree(cfg, [], trees))["detected"] == 0


def test_hectare_time_matches_hand_calculation():
    """17 rows need 18 lanes of 98.6 m plus 17 moves of 5.8 m, at 0.4 m/s."""
    assert hectare_hours(Config.load()) == pytest.approx((18 * 98.6 + 17 * 5.8) / 0.4 / 3600, rel=1e-6)


def test_e4_sweeps_position_and_heading_drift():
    spec = yaml.safe_load((ROOT / "configs" / "experiments" / "E4.yaml").read_text(encoding="utf-8"))
    assert {"pose.drift_frac", "pose.gyro_bias_std_deg_s"} <= set(spec["sweeps"])
    for key, values in {**spec["sweeps"], **spec["compare"]}.items():
        for v in values:
            Config.load({key: v})


def test_no_calibration_changes_nothing():
    f = SensorFrames(np.array([[2.0, np.nan]]), np.ones((1, 2)), np.zeros((1, 2), bool), np.full((1, 2), np.nan))
    assert np.array_equal(apply_calibration(f, Calibration()).range, f.range, equal_nan=True)
