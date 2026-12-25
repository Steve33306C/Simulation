"""Checks of the config, plot, trajectory, sensor, cache and pose models."""
import numpy as np
import open3d as o3d
import pytest
from scipy.special import ellipe

from forestsim.config import ROOT, Config, parameters_markdown
from forestsim.plot_gen import make_plot, make_tree, outline_area, tape_girth
from forestsim.pose import estimate_pose, heading_error
from forestsim.raycache import cast, make_scene
from forestsim.sensor import RULES, combine_full, combine_subrays, draw_device, measure, noise_std, subray_directions, zone_directions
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
    d = zone_directions(cfg)
    fwd, side = d[:, 2], d[:, 0]
    A = fwd ** 2 + side ** 2
    disc = (2 * fwd) ** 2 - A * (4 - 0.15 ** 2)
    exact = (2 * fwd - np.sqrt(np.where(disc > 0, disc, np.nan))) / A
    use = (c["hit_id"] == 0) & (abs(np.degrees(np.arctan2(side, fwd))) < 2.5)
    assert use.sum() > 100
    assert np.abs(c["ranges"][0] - exact)[use].max() < 0.002


def test_mixing_rules():
    depth = np.array([[2.0] * 4 + [3.0] * 12, [2.0] * 2 + [3.0] * 14, [2.0] * 8 + [np.inf] * 8, [np.inf] * 16])
    c = combine_subrays(depth, np.ones_like(depth), np.where(depth < 2.5, 7, 9), 0.05, 0.25)
    got = dict(zip(RULES, c["ranges"]))
    assert np.allclose(got["first_peak"], [2, 3, 2, np.nan], equal_nan=True)
    assert np.allclose(got["mean"], [2.75, 2.875, 2, np.nan], equal_nan=True)
    assert np.allclose(got["strongest_peak"], [3, 3, 2, np.nan], equal_nan=True)
    assert list(c["hit_id"]) == [7, 9, 7, -1] and np.isinf(c["span"][2])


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
        args = depth, np.abs((ans["primitive_normals"].numpy() * w).sum(-1)), ids, 0.05, 0.25
        fast, full = combine_subrays(*args, 8.0), combine_full(*args)
        seen = depth.min(1) <= 8.0
        assert seen.any() and np.isnan(fast["ranges"][:, ~seen]).all()
        for k in full:
            assert np.allclose(fast[k][..., seen], full[k][..., seen], atol=1e-6, equal_nan=True), k


def test_sensor_layers():
    cfg = Config.load(OFF)
    zones = cfg["sensor.zones_h"] * cfg["sensor.zones_v"]
    dev = draw_device(cfg, cfg.rng("dev"))
    for dist in (1.5, 3.0):
        clean = np.full((400, zones), dist)
        args = clean, np.zeros_like(clean), np.ones_like(clean)
        assert np.array_equal(measure(cfg, cfg.rng("m"), dev, *args)[0], clean)
        noisy = measure(cfg.override({"layers.noise": True}), cfg.rng("m"), dev, *args)[0]
        assert noisy.std() == pytest.approx(float(noise_std(cfg, dist)), rel=0.01)
        biased = measure(cfg.override({"layers.range_bias": True}), cfg.rng("m"), dev, *args)[0]
        assert np.allclose(biased - dist, dist * dev.scale + dev.offset)
    assert float(noise_std(cfg, 1.5)) == pytest.approx(0.00155, abs=1e-5)


def test_perfect_pose_when_layers_off():
    cfg = Config.load(OFF)
    tj = make_trajectory(cfg, 0)
    R, p = estimate_pose(cfg, cfg.rng("p"), tj.t, tj.rot, tj.pos)
    assert np.allclose(R, tj.rot) and np.allclose(p, tj.pos)


def test_heading_error_is_random_and_survives_turning_back():
    """Turn 90 degrees away and back: the error must stay, and match the random-walk size."""
    cfg = Config.load({"pose.gyro_arw_deg_sqrt_s": 0.0, "pose.gyro_bias_std_deg_s": 0.0})
    turned = np.full(180, 1.0)
    end = [heading_error(cfg, cfg.rng("h", i), np.full(180, 0.01), turned, np.zeros(180))[-1] for i in range(2000)]
    assert np.std(end) == pytest.approx(0.01 * np.sqrt(180), rel=0.06)
    assert abs(np.mean(end)) < 0.01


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
