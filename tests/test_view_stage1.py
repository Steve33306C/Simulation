"""Checks of the debug viewer that need no window."""
import argparse

import numpy as np
import pytest

from experiments.view_stage1 import SENSOR_LAYERS, frame_range, load, parse_args, scene_view, slice_view
from forestsim.config import Config


@pytest.fixture(scope="module")
def runs():
    """The same sparse walk (every 30th frame) with and without sensor errors."""
    sparse = {"trajectory.frame_decimation": 30}
    return (load(Config.load(sparse), 0),
            load(Config.load({**sparse, **{f"layers.{k}": False for k in SENSOR_LAYERS}}), 0))


def test_options():
    a = parse_args(["--plot", "2", "--frames", "1000:1300", "--pose", "est", "--tree", "7", "--no-sensor-errors"])
    assert (a.plot, a.frames, a.pose, a.tree, a.no_sensor_errors) == (2, (1000, 1300), "est", 7, True)
    for bad in ("1300:1000", "12", "a:b"):
        with pytest.raises(argparse.ArgumentTypeError):
            frame_range(bad)


def test_sensor_switch_removes_errors_but_keeps_the_pose(runs):
    noisy, clean = runs
    assert np.array_equal(noisy.poses["est"][1], clean.poses["est"][1])
    both = np.isfinite(noisy.frames.range) & np.isfinite(clean.frames.range)
    assert not np.allclose(noisy.frames.range[both], clean.frames.range[both], atol=1e-3)


def test_error_free_slice_lies_on_the_true_outline(runs):
    run = runs[1]
    points = np.asarray(slice_view(run, None, "true", "range", 7)[0][-1].points)
    r = np.hypot(*(points[:, :2] - run.trees[7].true_section.mean(0)).T)
    assert len(points) > 10 and np.median(abs(r - run.trees[7].true_dbh / 2)) < 0.01


@pytest.mark.parametrize("pose", ["true", "est"])
@pytest.mark.parametrize("colour", ["range", "tree"])
def test_scene_builds(runs, pose, colour):
    shapes, camera = scene_view(runs[0], (100, 130), pose, colour)
    assert len(shapes) == len(runs[0].trees) + 5 and len(shapes[-1].points) > 1000
    with pytest.raises(SystemExit):
        slice_view(runs[0], None, pose, colour, 99)
