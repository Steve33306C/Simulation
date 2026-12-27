"""Run the simulated device over one plot. The only place where DeviceOutput is built."""
from dataclasses import dataclass

from .calibration import Calibration, apply_calibration, calibrate
from .device import DeviceOutput
from .plot_gen import make_plot
from .pose import estimate_pose
from .raycache import clean_scan
from .sensor import draw_device, measure
from .trajectory import make_trajectory


@dataclass
class Truth:
    """Ground truth of a run. For metrics and debug tools only."""
    trees: list
    traj: object
    device: object
    calibration: Calibration


def make_device_output(cfg, trees, traj, scan, *seed):
    """Add sensor, calibration and pose errors to a clean scan. Returns ``(DeviceOutput, Truth)``.

    Each error source has its own random stream, so switching one off does not change the others.
    """
    device = draw_device(cfg, cfg.rng("device", *seed))
    cal = calibrate(cfg, cfg.rng("calibration", *seed), device) if cfg["calibration.enabled"] else Calibration()
    frames = apply_calibration(measure(cfg, cfg.rng("sensor", *seed), device, scan), cal)
    rot, pos = estimate_pose(cfg, cfg.rng("pose", *seed), traj.t, traj.rot, traj.pos)
    return DeviceOutput(frames, rot, pos, traj.t.copy()), Truth(trees, traj, device, cal)


def simulate(cfg, plot, seed):
    """Simulate walk number ``seed`` through plot number ``plot``."""
    trees, traj = make_plot(cfg, plot), make_trajectory(cfg, plot)
    return make_device_output(cfg, trees, traj, clean_scan(cfg, plot, trees, traj), plot, seed)
