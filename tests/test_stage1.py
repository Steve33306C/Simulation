"""Checks of the config, plot, trajectory, sensor, cache and pose models."""
import numpy as np
import open3d as o3d
import pytest
from scipy.special import ellipe

from forestsim.config import ROOT, Config, parameters_markdown
from forestsim.plot_gen import bark_field, make_plot, make_tree, outline_area, tape_girth
from forestsim.pose import estimate_pose, heading_error
from forestsim.geometry import grid_directions
from forestsim.pipeline.preprocess import select_zones, to_world
from forestsim.raycache import cast, make_scene
from forestsim.sensor import (RULES, CleanScan, SensorFrames, bias_limit, combine_full, combine_subrays, draw_device,
                              measure, noise_std, subray_directions)
from forestsim.trajectory import look_rotation, make_trajectory

ROUND = {"trunk.out_of_round_max": 0.0, "trunk.harmonic_max": 0.0, "trunk.taper_min_per_m": 0.0,
         "trunk.taper_max_per_m": 0.0, "trunk.lean_max_deg": 0.0, "trunk.bark_min_m": 0.0, "trunk.bark_max_m": 0.0}
LAYERS = [f"layers.{k}" for k in Config.load().data["layers"]]
OFF = {k: False for k in LAYERS}


def test_config_rejects_unknown_names_and_sources():
    with pytest.raises(KeyError):
        Config.load({"sensor.nonsense": 1})
    bad = Config.load().data
    bad["sensor"]["zones_h"]["source"] = "a hunch"
    with pytest.raises(ValueError):
        Config(bad)


def test_parameters_doc_matches_yaml():
    assert (ROOT / "docs" / "PARAMETERS.md").read_text(encoding="utf-8") == parameters_markdown(Config.load())


def test_round_trunk_truth_is_its_diameter():
    cfg = Config.load(ROUND)
    tr = make_tree(cfg, cfg.rng("t"), 0, 0, 0, 0.3)
    assert abs(tr.true_dbh - 0.3) < 5e-5 and abs(tr.true_area_dbh - 0.3) < 5e-5


def test_girth_and_area_of_known_ellipse():
    a, b, th = 0.16, 0.14, np.linspace(0, 2 * np.pi, 2000, endpoint=False)
    pts = np.stack([a * np.cos(th), b * np.sin(th)], -1)
    assert tape_girth(pts) == pytest.approx(4 * a * ellipe(1 - (b / a) ** 2), rel=1e-5)
    assert outline_area(pts) == pytest.approx(np.pi * a * b, rel=1e-5)


def test_plots_are_reproducible_and_differ():
    cfg = Config.load()
    a, b, c = make_plot(cfg, 0), make_plot(cfg, 0), make_plot(cfg, 1)
    assert [t.true_dbh for t in a] == [t.true_dbh for t in b]
    assert a[0].true_dbh != c[0].true_dbh


def test_trajectory_has_five_lanes_and_sees_both_sides():
    cfg = Config.load()
    tj = make_trajectory(cfg, 0)
    assert set(tj.lane) == {-1, 0, 1, 2, 3, 4}
    assert np.allclose(np.linalg.det(tj.rot), 1)
    for lane in (1, 2, 3):
        look_y = tj.rot[tj.lane == lane][:, 1, 2]
        assert look_y.max() > 0.98 and look_y.min() < -0.98
    assert tj.rot[tj.lane == 0][:, 1, 2].mean() > 0.8 and tj.rot[tj.lane == 4][:, 1, 2].mean() < -0.8


def test_raycast_matches_exact_cylinder():
    cfg = Config.load(ROUND)
    tr = make_tree(cfg, cfg.rng("t"), 0, 2.0, 0.0, 0.3)
    c = cast(cfg, make_scene([tr]), look_rotation(np.array([0.0])), np.array([[0, 0, 1.3]]))
    d = grid_directions(cfg, 1).reshape(-1, 3)
    fwd, side = d[:, 2], d[:, 0]
    A = fwd ** 2 + side ** 2
    disc = (2 * fwd) ** 2 - A * (4 - 0.15 ** 2)
    exact = (2 * fwd - np.sqrt(np.where(disc > 0, disc, np.nan))) / A
    use = (c["hit_id"] == 0) & (abs(np.degrees(np.arctan2(side, fwd))) < 2.5)
    assert use.sum() > 100
    assert np.abs(c["range"] - exact)[use].max() < 0.002


def test_mixing_rules_and_second_return():
    inf, nan = np.inf, np.nan
    depth = np.array([[2.0] * 4 + [3.0] * 12, [2.0] * 2 + [3.0] * 14, [2.0] * 8 + [inf] * 8, [inf] * 16, [2.0] * 8 + [9.0] * 8])
    cos, ids = np.full_like(depth, 0.5), np.where(depth < 2.5, 7, 9)
    want = {"first_peak": ([2, 3, 2, nan, 2], [3, nan, nan, nan, nan], [4, 14, 8, 0, 8], [7, 9, 7, -1, 7]),
            "strongest_peak": ([3, 3, 2, nan, 2], [2, nan, nan, nan, nan], [12, 14, 8, 0, 8], [9, 9, 7, -1, 7]),
            "mean": ([2.75, 2.875, 2, nan, 2], [nan] * 5, [16, 16, 8, 0, 8], [7, 7, 7, -1, 7])}
    assert set(want) == set(RULES)
    for rule, (rng, second, hits, hit) in want.items():
        c = combine_subrays(depth, cos, ids, rule, 0.05, 0.25, 8.0)
        assert np.allclose(c["range"], rng, equal_nan=True), rule
        assert np.allclose(c["second_range"], second, equal_nan=True), rule
        assert np.allclose(c["fraction"] * 16, hits) and list(c["hit_id"]) == hit, rule
        assert np.allclose(c["cos"], np.where(np.array(hits) > 0, 0.5, 0)), rule


def test_fast_combine_matches_full():
    """On a real scene the shortcut must give the same answer as sorting every zone."""
    cfg = Config.load()
    n = cfg["sensor.subrays"] ** 2
    scene, tj = make_scene(make_plot(cfg, 0)), make_trajectory(cfg, 0)
    d = subray_directions(cfg)
    for f in range(0, len(tj.t), 700):
        w = (d @ tj.rot[f].T).astype(np.float32)
        ans = scene.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(tj.pos[f].astype(np.float32), w.shape), w], -1)))
        depth, ids = ans["t_hit"].numpy().reshape(-1, n), ans["geometry_ids"].numpy().astype(np.int64).reshape(-1, n)
        cos = np.abs((ans["primitive_normals"].numpy() * w).sum(-1))
        for rule in RULES:
            fast = combine_subrays(depth, cos, ids, rule, 0.05, 0.25, 8.0)
            full = combine_full(np.where(depth > 8.0, np.inf, depth), cos, ids, rule, 0.05, 0.25)
            assert np.isfinite(fast["range"]).any()
            for k in full:
                assert np.allclose(fast[k], full[k], atol=1e-6, equal_nan=True), (rule, k)


def flat_scan(cfg, dist, frames=400, second=np.nan):
    """A wall seen head-on by every zone, optionally with a second surface behind it."""
    shape = (frames, cfg["sensor.zones_h"] * cfg["sensor.zones_v"])
    return CleanScan(np.full(shape, dist), np.full(shape, second), np.ones(shape), np.ones(shape))


def test_sensor_layers():
    cfg = Config.load(OFF)
    dev = draw_device(cfg, cfg.rng("dev"))
    for dist in (1.5, 3.0):
        scan = flat_scan(cfg, dist, second=dist + 1)
        got = measure(cfg, cfg.rng("m"), dev, scan)
        assert np.array_equal(got.range, scan.range) and np.array_equal(got.second_range, scan.second_range)
        assert got.has_second.all() and (got.signal == 1).all()
        noisy = measure(cfg.override({"layers.noise": True}), cfg.rng("m"), dev, scan)
        assert noisy.range.std() == pytest.approx(float(noise_std(cfg, dist)), rel=0.01)
        assert noisy.second_range.std() == pytest.approx(float(noise_std(cfg, dist + 1)), rel=0.01)
        biased = measure(cfg.override({"layers.range_bias": True}), cfg.rng("m"), dev, scan)
        assert np.allclose(biased.range - dist, dist * dev.scale + dev.offset)
    assert float(noise_std(cfg, 1.5)) == pytest.approx(0.00155, abs=1e-5)


def test_dropped_zones_report_nothing():
    cfg = Config.load({**OFF, "layers.dropouts": True, "sensor.dropout_base": 0.3})
    got = measure(cfg, cfg.rng("m"), draw_device(cfg, cfg.rng("dev")), flat_scan(cfg, 2.0, second=3.0))
    gone = np.isnan(got.range)
    assert gone.mean() == pytest.approx(0.3, abs=0.01)
    assert (got.signal[gone] == 0).all() and not got.has_second[gone].any()
    assert np.array_equal(got.has_second, np.isfinite(got.second_range))


def test_uncalibrated_bias_stays_within_datasheet_envelope():
    cfg = Config.load()
    r = np.linspace(0.5, 3.5, 601)
    devs = [draw_device(cfg, cfg.rng("dev", i)) for i in range(2000)]
    err = np.array([abs(d.offset + d.scale * r) for d in devs])
    ratio = (err / bias_limit(cfg, r)).max(1)
    assert ratio.max() <= 1 + 1e-9
    assert ratio.max() > 0.99 and np.mean([d.offset for d in devs]) == pytest.approx(0, abs=2e-4)


def test_pipeline_selects_zones_from_sensor_output_only():
    cfg = Config.load()
    f = SensorFrames(np.array([[2.0, 2.0, 2.0, 4.0, np.nan]]), np.array([[1.0, 0.1, 1.0, 1.0, 0.0]]),
                     np.array([[False, False, True, False, False]]), np.array([[np.nan, np.nan, 3.0, np.nan, np.nan]]))
    assert select_zones(cfg, f, 3.5).tolist() == [[True, False, False, False, False]]
    loose = cfg.override({"pipeline.reject_if_second_return": False, "pipeline.min_signal": 0.0})
    assert select_zones(loose, f, 3.5).tolist() == [[True, True, True, False, False]]


def test_ranges_convert_to_points_on_the_wall():
    """Ranges to a flat wall 2 m ahead (along +y) must become points with y = 2."""
    cfg = Config.load()
    d = grid_directions(cfg, 1).reshape(-1, 3)
    r = (2 / d[:, 2])[None]
    f = SensorFrames(r, np.ones_like(r), np.zeros_like(r, bool), np.full_like(r, np.nan))
    p, _, zone = to_world(cfg, f, np.ones_like(r, bool), look_rotation(np.array([np.pi / 2])), np.array([[0, 0, 1.3]]))
    assert np.allclose(p[:, 1], 2)
    assert p[zone == 0][0, 2] > 1.3 and p[zone == 0][0, 0] < 0      # first zone: top left


def test_perfect_pose_when_layers_off():
    cfg = Config.load(OFF)
    tj = make_trajectory(cfg, 0)
    R, p = estimate_pose(cfg, cfg.rng("p"), tj.t, tj.rot, tj.pos)
    assert np.allclose(R, tj.rot) and np.allclose(p, tj.pos)


TURN = np.repeat([1.0, -1.0], 90)       # 90 degrees away, then 90 back, 0.5 s per degree
NO_GYRO_NOISE = {"pose.gyro_arw_deg_sqrt_s": 0.0, "pose.gyro_bias_std_deg_s": 0.0}


def turn_and_back(overrides, seeds=1):
    """Heading error over the turn, (seeds, 180)."""
    cfg = Config.load(overrides)
    return np.array([heading_error(cfg, cfg.rng("h", i), np.full(180, 0.5), TURN, abs(TURN), np.zeros(180)) for i in range(seeds)])


def test_scale_factor_error_cancels_on_turning_back():
    err = turn_and_back(NO_GYRO_NOISE, 2000)
    assert np.allclose(err[:, -1], 0, atol=1e-12)
    away = err[:, 89]
    assert abs(away).max() <= 0.005 * 90 and away.std() == pytest.approx(0.45 / np.sqrt(3), rel=0.05)


def test_gyro_noise_and_bias_survive_turning_back():
    noise = turn_and_back({"pose.gyro_bias_std_deg_s": 0.0}, 2000)[:, -1]
    assert noise.std() == pytest.approx(0.0028 * np.sqrt(90), rel=0.06)
    bias = turn_and_back({"pose.gyro_arw_deg_sqrt_s": 0.0}, 2000)[:, -1]
    c, L = 100.0, 90.0
    assert bias.std() == pytest.approx(0.005 * np.sqrt(2 * c * (L - c * (1 - np.exp(-L / c)))), rel=0.06)


def test_pessimistic_turning_error_is_off_by_default_and_survives():
    assert not Config.load()["layers.heading_turn_random"]
    end = turn_and_back({**NO_GYRO_NOISE, "layers.heading_turn_random": True}, 2000)[:, -1]
    assert end.std() == pytest.approx(0.01 * np.sqrt(180), rel=0.06)


def test_bark_is_correlated_along_the_trunk():
    """Bark at 1.30 m and 1.35 m is nearly the same; far apart along the trunk it is unrelated."""
    cfg = Config.load()
    f = np.array([bark_field(cfg.rng("b", i), 81, 240, 0.15, 0.05, 0.003, 0.03, 0.3) for i in range(50)])
    assert np.allclose(np.ptp(f, axis=(1, 2)), 0.003)

    def corr(a, b):
        return np.corrcoef(f[:, a].ravel(), f[:, b].ravel())[0, 1]
    assert corr(26, 27) == pytest.approx(np.exp(-(0.05 / 0.3) ** 2), abs=0.02)
    assert abs(corr(26, 56)) < 0.1


def test_tape_truth_is_never_below_area_truth():
    trees = make_plot(Config.load(), 0)
    assert all(t.true_dbh >= t.true_area_dbh for t in trees)


def test_position_drift_size():
    """RMS drift per axis matches the closed form of an integrated Gauss-Markov error."""
    cfg = Config.load({**OFF, "layers.position_drift": True})
    n, L, c = 351, 35.0, cfg["pose.drift_corr_m"]
    t, pos = np.linspace(0, L / 0.4, n), np.zeros((n, 3))
    pos[:, 0] = np.linspace(0, L, n)
    rot = look_rotation(np.zeros(n))
    err = np.array([(estimate_pose(cfg, cfg.rng("d", i), t, rot, pos)[1] - pos)[-1, :2] for i in range(400)])
    expect = cfg["pose.drift_frac"] * np.sqrt(2 * c * (L - c * (1 - np.exp(-L / c))))
    assert np.sqrt((err ** 2).mean()) == pytest.approx(expect, rel=0.1)
