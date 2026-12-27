"""E0 verification (plan section 7). These must pass before any experiment is run."""
import ast
import dataclasses
import functools

import numpy as np
import pytest

from forestsim.config import ROOT, Config
from forestsim.device import DeviceOutput, SensorFrames
from forestsim.pipeline.fit import fully_on_trunk, outline_dbh, robust_circle, smooth_outline
from forestsim.pipeline.run import map_points, measure_trees
from forestsim.plot_gen import make_tree
from forestsim.raycache import cast_scan
from forestsim.simulate import make_device_output
from forestsim.trajectory import make_loop

ALLOWED = {"numpy", "scipy", "sklearn", "open3d", "dataclasses", "geometry", "config", "device"}
ROUND = {"trunk.out_of_round_max": 0.0, "trunk.harmonic_max": 0.0, "trunk.taper_min_per_m": 0.0,
         "trunk.taper_max_per_m": 0.0, "trunk.lean_max_deg": 0.0, "trunk.bark_min_m": 0.0, "trunk.bark_max_m": 0.0}
NO_ERRORS = {**{f"layers.{k}": False for k in Config.load().data["layers"]}, "calibration.enabled": False}


def loop_scan(overrides, dbh=0.30, seed=0):
    """Walk once around one trunk at 1.5 m. Returns ``(config, DeviceOutput, tree)``."""
    return _loop_scan(tuple(overrides.items()), dbh, seed)


@functools.lru_cache
def _loop_scan(overrides, dbh, seed):
    cfg = Config.load({**NO_ERRORS, **dict(overrides)})
    tree = make_tree(cfg, cfg.rng("e0", seed), 0, 0.0, 0.0, dbh)
    walk = make_loop(cfg, seed, (0.0, 0.0), 1.5)
    out, _ = make_device_output(cfg, [tree], walk, cast_scan(cfg, [tree], walk)[0], seed)
    return cfg, out, tree


def measure_one(cfg, out):
    found = measure_trees(cfg, out)
    assert len(found) == 1 and found[0].arc_deg == 360
    return found[0]


@pytest.mark.parametrize("dbh", [0.20, 0.30, 0.45])
def test_a_perfect_cylinder(dbh):
    """(a) No errors, full coverage: DBH error below 0.5 mm for both estimators."""
    cfg, out, tree = loop_scan(ROUND, dbh)
    m = measure_one(cfg, out)
    assert abs(m.dbh_a - tree.true_dbh) < 0.0005 and abs(m.dbh_b - tree.true_dbh) < 0.0005


@pytest.mark.parametrize("arc_deg", [360, 240, 180])
def test_b_noise_scatter_matches_theory(arc_deg):
    """(b) Noise only: scatter of the fitted diameter within 20% of the least-squares prediction."""
    cfg, sigma, n = Config.load(), 0.005, 400
    th = np.radians(np.linspace(0, arc_deg, n, endpoint=False))
    ring = np.stack([np.cos(th), np.sin(th)], -1)
    jac = np.column_stack([ring, np.ones(n)])
    expect = 2 * sigma * np.sqrt(np.linalg.inv(jac.T @ jac)[2, 2])
    rng = cfg.rng("e0-noise", arc_deg)
    d = [2 * robust_circle(cfg, ring * (0.15 + rng.normal(0, sigma, (n, 1))))[1] for _ in range(600)]
    assert np.std(d) == pytest.approx(expect, rel=0.2)
    assert abs(np.mean(d) - 0.30) < 0.0005


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_c_out_of_round_trunk(seed):
    """(c) Out-of-round trunk with known girth, full coverage: estimator B within 1 mm of girth / pi."""
    cfg, out, tree = loop_scan({**ROUND, "trunk.out_of_round_max": 0.05}, seed=seed)
    assert abs(measure_one(cfg, out).dbh_b - tree.true_dbh) < 0.001


def test_c_exact_ellipse():
    """(c) The estimator itself: points on a 5% ellipse give the diameter of equal area."""
    cfg, th = Config.load(), np.linspace(0, 2 * np.pi, 720, endpoint=False)
    xy = np.stack([0.1575 * np.cos(th), 0.1425 * np.sin(th)], -1)
    centre, radius, _ = robust_circle(cfg, xy)
    assert outline_dbh(smooth_outline(cfg, xy, centre, radius)) == pytest.approx(2 * np.sqrt(0.1575 * 0.1425), abs=2e-4)


def dbh_change(shift, registration):
    """Change of estimator B when every range is ``shift`` too long."""
    cfg, out, _ = loop_scan(ROUND)
    cfg = cfg.override({"pipeline.registration": registration})
    biased = dataclasses.replace(out, frames=dataclasses.replace(out.frames, range=out.frames.range + shift))
    return measure_one(cfg, biased).dbh_b - measure_one(cfg, out).dbh_b


@pytest.mark.parametrize("shift", [0.005, -0.005])
def test_d_range_offset_changes_dbh_by_twice_as_much(shift):
    """(d) With the pose fixed, ranges too long by D make the trunk look about 2 D thinner, and the reverse.

    The error lies along the ray, so a zone that meets the bark at an angle moves the surface by only
    D cos(incidence). The exact expectation is therefore -2 D times the mean cosine of the points used.
    """
    cfg, out, _ = loop_scan(ROUND)
    p = map_points(cfg.override({"pipeline.registration": False}), out)
    p = p.pick(abs(p.xyz[:, 2] - 1.3) <= 0.05)
    xy, origin = p.xyz[:, :2], np.zeros(2)
    p = p.pick(fully_on_trunk(cfg, xy, p.eye, p.dist, origin, 0.15))
    ray, normal = p.eye - p.xyz[:, :2], p.xyz[:, :2]
    cos = (ray * normal).sum(1) / np.hypot(*ray.T) / np.hypot(*normal.T)
    change = dbh_change(shift, registration=False)
    assert change == pytest.approx(-2 * shift * cos.mean(), abs=0.0005)
    assert change == pytest.approx(-2 * shift, rel=0.2)


def test_registration_absorbs_most_of_a_range_offset():
    """Not part of E0: a range offset looks like standing closer or farther, so alignment removes most of it."""
    assert abs(dbh_change(0.005, registration=True)) < 0.005


def test_e_pipeline_cannot_reach_ground_truth():
    """(e) Pipeline files may import only general libraries, sensor geometry, config, the device boundary and each other."""
    folder = ROOT / "forestsim" / "pipeline"
    own = {p.stem for p in folder.glob("*.py")}
    for path in folder.glob("*.py"):
        text = path.read_text(encoding="utf-8")
        for node in ast.walk(ast.parse(text)):
            names = [a.name for a in node.names] if isinstance(node, (ast.Import, ast.ImportFrom)) else []
            if isinstance(node, ast.ImportFrom) and node.module:
                names = [node.module]
            for n in names:
                top = n.removeprefix("forestsim.").removeprefix("pipeline.").split(".")[0]
                assert top in ALLOWED | own, f"{path.name} imports {n}"
        for word in ("true_", "hit_id", "nominal_dbh", "np.load", "open("):
            assert word not in text, f"{path.name} mentions {word}"


def test_e_device_output_holds_only_what_the_device_knows():
    """(e) The pipeline's input has no true pose, hit IDs or tree data."""
    cfg = Config.load(ROUND)
    tree = make_tree(cfg, cfg.rng("e0"), 0, 0.0, 0.0, 0.3)
    walk = make_loop(cfg, 0, (0.0, 0.0), 1.5)
    scan, ids = cast_scan(cfg, [tree], walk)
    out, _ = make_device_output(cfg, [tree], walk, scan, 0)
    assert set(vars(out)) == {"frames", "rot", "pos", "t"}
    assert set(vars(out.frames)) == {"range", "signal", "has_second", "second_range"}
    given = [out.rot, out.pos, out.t, *vars(out.frames).values()]
    assert all(type(a) is np.ndarray and len(a) == len(walk.t) for a in given)
    secret = [walk.rot, walk.pos, scan.range, scan.second_range, scan.cos_inc, scan.fraction, ids]
    for a in given:
        for b in secret:
            assert not np.shares_memory(a, b)
            assert a.shape != b.shape or not np.allclose(a, b, atol=1e-6, equal_nan=True)


def test_e_pipeline_accepts_nothing_else():
    """(e) Any other input is refused, and DeviceOutput is built in one place only."""
    empty = SensorFrames(*(np.zeros((1, 1)),) * 4)
    for wrong in (empty, {"frames": empty}, None):
        with pytest.raises(TypeError):
            measure_trees(Config.load(), wrong)
    builders = [p.name for d in ("forestsim", "experiments") for p in (ROOT / d).rglob("*.py")
                if f"{DeviceOutput.__name__}(" in p.read_text(encoding="utf-8")]
    assert builders == ["simulate.py"]
