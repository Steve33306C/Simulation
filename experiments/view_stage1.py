"""Interactive 3D viewer for checking stage 1. Debug tool only: it uses ground truth freely.

Run: python -m experiments.view_stage1 --help
"""
import argparse
from types import SimpleNamespace

import matplotlib
import numpy as np
import open3d as o3d

from forestsim.config import Config
from forestsim.geometry import grid_directions
from forestsim.pipeline.preprocess import select_zones, to_world
from forestsim.plot_gen import make_plot
from forestsim.pose import estimate_pose
from forestsim.raycache import clean_scan, true_hit_ids
from forestsim.sensor import draw_device, measure
from forestsim.trajectory import make_trajectory

SENSOR_LAYERS = ("noise", "fixed_pattern", "range_bias", "thermal", "dropouts", "outliers")

# Display settings only; none of these affect the simulation.
BLUE, ORANGE, INK, GROUND, GRID = "#257de0", "#f47230", "#191919", "#e7e7e7", "#c2c2c2"
TREE_COLOURS = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647")
MAX_POINTS = 2_000_000
PATH_RADIUS, FOV_RADIUS, PATH_STEP = 0.03, 0.02, 20     # metres, metres, frames
GRID_STEP = 0.10                                        # metres, in the slice view
SLICE_ZOOM = 1.3


def rgb(colour):
    return np.array(matplotlib.colors.to_rgb(colour))


def ramp(name, values, lo, hi):
    """Colours from light (lo) to dark (hi); the palest part is skipped so it shows on white."""
    share = np.clip((np.asarray(values, float) - lo) / max(hi - lo, 1e-9), 0, 1)
    return matplotlib.colormaps[name](0.3 + 0.7 * share)[..., :3]


def frame_range(text):
    """Parse ``start:stop``."""
    try:
        a, b = (int(v) for v in text.split(":"))
    except ValueError:
        raise argparse.ArgumentTypeError("use start:stop, for example 1000:1300") from None
    if not 0 <= a < b:
        raise argparse.ArgumentTypeError("start must be 0 or more, and below stop")
    return a, b


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="3D viewer for checking the plot, walk, sensor and pose models.")
    p.add_argument("--plot", type=int, default=0, help="plot number (default 0)")
    p.add_argument("--frames", type=frame_range, help="frames to show, start:stop (default 1000:1300, or the whole walk with --tree)")
    p.add_argument("--pose", choices=("true", "est"), default="true", help="place points with the true or the estimated pose")
    p.add_argument("--color", choices=("range", "tree"), default="range", help="colour points by range or by tree")
    p.add_argument("--fov-frame", type=int, help="frame at which to draw the field of view (default: middle of --frames)")
    p.add_argument("--tree", type=int, help="show only this tree's 1.3 m slice, from above")
    p.add_argument("--no-sensor-errors", action="store_true", help="turn all sensor error layers off")
    return p.parse_args(argv)


def load(cfg, plot):
    """Simulate one plot. The pose has its own random stream, so sensor switches do not change it."""
    trees, traj = make_plot(cfg, plot), make_trajectory(cfg, plot)
    scan = clean_scan(cfg, plot, trees, traj)
    rng = cfg.rng("view-sensor", plot)
    frames = measure(cfg, rng, draw_device(cfg, rng), scan)
    poses = {"true": (traj.rot, traj.pos),
             "est": estimate_pose(cfg, cfg.rng("view-pose", plot), traj.t, traj.rot, traj.pos)}
    return SimpleNamespace(cfg=cfg, trees=trees, traj=traj, frames=frames, poses=poses, ids=true_hit_ids(cfg, plot))


def lines(points, pairs, colour):
    ls = o3d.geometry.LineSet(o3d.utility.Vector3dVector(points), o3d.utility.Vector2iVector(pairs))
    ls.paint_uniform_color(rgb(colour))
    return ls


def tube(points, pairs, colour, radius):
    """Line drawn as thin rods, because Open3D draws plain lines only one pixel wide."""
    mesh = o3d.geometry.TriangleMesh()
    for a, b in pairs:
        d = points[b] - points[a]
        length = np.linalg.norm(d)
        if length < 1e-6:
            continue
        rod = o3d.geometry.TriangleMesh.create_cylinder(radius, length, resolution=8, split=1)
        x = np.cross([0, 0, 1], d / length)
        s = np.linalg.norm(x)
        if s > 1e-9:
            rod.rotate(o3d.geometry.get_rotation_matrix_from_axis_angle(x / s * np.arctan2(s, d[2] / length)), (0, 0, 0))
        mesh += rod.translate((points[a] + points[b]) / 2)
    mesh.paint_uniform_color(rgb(colour))
    mesh.compute_vertex_normals()
    return mesh


def path_tube(pos, colour):
    p = pos[np.unique(np.append(np.arange(0, len(pos), PATH_STEP), len(pos) - 1))]
    return tube(p, [(i, i + 1) for i in range(len(p) - 1)], colour, PATH_RADIUS)


def fov_wireframe(cfg, rot, pos):
    """Pyramid of the field of view, drawn out to the pipeline's fitting range."""
    d = grid_directions(cfg, cfg["sensor.subrays"])
    corners = np.array([d[0, 0], d[0, -1], d[-1, -1], d[-1, 0]]) * cfg["pipeline.max_fit_range_m"]
    pts = np.vstack([pos, pos + corners @ rot.T])
    return tube(pts, [(0, 1), (0, 2), (0, 3), (0, 4), (1, 2), (2, 3), (3, 4), (4, 1)], INK, FOV_RADIUS)


def cloud(points, colours):
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    pc.colors = o3d.utility.Vector3dVector(colours)
    return pc


def in_frames(run, span):
    """Mask of the chosen frames, and the frame limits after clipping to the walk."""
    n = len(run.traj.t)
    a, b = span or (0, n)
    if a >= n:
        raise SystemExit(f"--frames starts at {a}, but this walk has only frames 0 to {n - 1}.")
    mask = np.zeros((n, 1), bool)
    mask[a:min(b, n)] = True
    return mask, a, min(b, n)


def scene_view(run, span, pose, colour_by, fov_frame=None):
    """Whole plot: ground, trunks, both paths, field of view and every valid point of the chosen frames."""
    cfg, (rot, pos) = run.cfg, run.poses[pose]
    mask, a, b = in_frames(run, span)
    k = (a + b) // 2 if fov_frame is None else fov_frame
    if not 0 <= k < len(run.traj.t):
        raise SystemExit(f"--fov-frame must be between 0 and {len(run.traj.t) - 1}.")
    dbh = np.array([t.true_dbh for t in run.trees])
    shapes = []
    for t, c in zip(run.trees, ramp("Greens", dbh, dbh.min(), dbh.max())):
        m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(t.vertices), o3d.utility.Vector3iVector(t.triangles))
        m.paint_uniform_color(c)
        m.compute_vertex_normals()
        shapes.append(m)
    lo, hi = run.traj.pos[:, :2].min(0) - 2, run.traj.pos[:, :2].max(0) + 2
    g = o3d.geometry.TriangleMesh.create_box(*(hi - lo), 0.01).translate((*lo, -0.02))
    g.paint_uniform_color(rgb(GROUND))
    g.compute_vertex_normals()

    p, f, z = to_world(cfg, run.frames, np.isfinite(run.frames.range) & mask, rot, pos)
    step = -(-len(p) // MAX_POINTS) or 1
    p, f, z = p[::step], f[::step], z[::step]
    if colour_by == "tree":
        table = np.vstack([[rgb(TREE_COLOURS[i % len(TREE_COLOURS)]) for i in range(len(run.trees))], rgb(GRID)])
        colours = table[run.ids[f, z]]                      # the ground has the last ID, so it is grey
    else:
        colours = ramp("Purples", run.frames.range[f, z], 0, cfg["sensor.range_max_m"])
    print(f"Plot: {len(run.trees)} trees, walk has frames 0 to {len(run.traj.t) - 1}")
    print(f"Showing frames {a} to {b - 1} with the {'true' if pose == 'true' else 'estimated'} pose: {len(p)} points"
          + (f" (every {step}th)" if step > 1 else ""))
    print(f"Trunks: light green {dbh.min() * 100:.1f} cm to dark green {dbh.max() * 100:.1f} cm true DBH")
    print("Points: " + ("one colour per tree (8 colours, repeated), ground grey" if colour_by == "tree"
                        else f"light purple 0 m to dark purple {cfg['sensor.range_max_m']:.0f} m range"))
    print(f"Blue: true path. Orange: estimated path. Black: field of view at frame {k}.")
    shapes += [g, path_tube(run.poses["true"][1], BLUE), path_tube(run.poses["est"][1], ORANGE),
               fov_wireframe(cfg, rot[k], pos[k]), cloud(p, colours)]
    return shapes, {"lookat": pos[k], "front": [-0.35, -0.75, 0.75], "up": [0, 0, 1], "zoom": 0.4, "point_size": 2.0}


def slice_view(run, span, pose, colour_by, tree_id):
    """One tree's points at breast height, as kept by the pipeline, over its true outline."""
    cfg, (rot, pos) = run.cfg, run.poses[pose]
    if not 0 <= tree_id < len(run.trees):
        raise SystemExit(f"--tree must be between 0 and {len(run.trees) - 1} for this plot.")
    tree, bh = run.trees[tree_id], cfg["trunk.breast_height_m"]
    mask, a, b = in_frames(run, span)
    p, f, z = to_world(cfg, run.frames, select_zones(cfg, run.frames, cfg["pipeline.max_fit_range_m"]) & mask & (run.ids == tree_id), rot, pos)
    keep = abs(p[:, 2] - bh) <= cfg["metrics.slice_half_height_m"]
    p, f, z = p[keep], f[keep], z[keep]
    r = run.frames.range[f, z]
    near, far = np.quantile(r, [0.05, 0.95]) if len(r) else (0, 1)      # ignore stray points
    colours = np.tile(rgb(TREE_COLOURS[tree_id % len(TREE_COLOURS)]), (len(p), 1)) if colour_by == "tree" else \
        ramp("Purples", r, near, far)
    flat = p * [1, 1, 0]

    # Fit the view to the outline and most points; a few outliers may lie outside it.
    everything = np.vstack([tree.true_section, np.quantile(p[:, :2], [0.05, 0.95], axis=0)]) if len(p) else tree.true_section
    lo, hi = np.floor(everything.min(0) / GRID_STEP) - 1, np.ceil(everything.max(0) / GRID_STEP) + 1
    grid, z_grid = [], -0.002
    for i in np.arange(lo[0], hi[0] + 1):
        grid += [(i, lo[1]), (i, hi[1])]
    for j in np.arange(lo[1], hi[1] + 1):
        grid += [(lo[0], j), (hi[0], j)]
    grid = np.column_stack([np.array(grid) * GRID_STEP, np.full(len(grid), z_grid)])
    inside = ((flat[:, :2] >= lo * GRID_STEP) & (flat[:, :2] <= hi * GRID_STEP)).all(1)

    n = len(tree.true_section)
    outline = np.column_stack([tree.true_section, np.full(n, 0.001)])
    print(f"Tree {tree_id}: true DBH {tree.true_dbh * 100:.1f} cm (tape), {tree.true_area_dbh * 100:.1f} cm (area)")
    print(f"Frames {a} to {b - 1} with the {'true' if pose == 'true' else 'estimated'} pose: {len(p)} points kept by the "
          f"pipeline within {bh} m +/- {cfg['metrics.slice_half_height_m'] * 100:.0f} cm; {(~inside).sum()} outside the view")
    print("Points: " + ("one colour for this tree" if colour_by == "tree" else f"light purple {near:.1f} m to dark purple {far:.1f} m range"))
    print(f"Black: true outline. Grey squares: {GRID_STEP * 100:.0f} cm.")
    shapes = [lines(grid, np.arange(len(grid)).reshape(-1, 2), GRID),
              tube(outline, [(i, (i + 1) % n) for i in range(n)], INK, 0.0008), cloud(flat[inside], colours[inside])]
    return shapes, {"lookat": [*((lo + hi) / 2 * GRID_STEP), 0], "front": [0, 0, 1], "up": [0, 1, 0], "zoom": SLICE_ZOOM, "point_size": 4.0}


def build(args):
    """Return the shapes and camera settings for the given options."""
    off = {f"layers.{k}": False for k in SENSOR_LAYERS} if args.no_sensor_errors else {}
    run = load(Config.load(off), args.plot)
    if args.tree is not None:
        return slice_view(run, args.frames, args.pose, args.color, args.tree)
    return scene_view(run, args.frames or (1000, 1300), args.pose, args.color, args.fov_frame)


def open_window(shapes, camera, title, visible=True):
    """Create the window with the starting camera and return it."""
    win = o3d.visualization.Visualizer()
    if not win.create_window(window_name=title, width=1280, height=800, visible=visible):
        raise SystemExit("Open3D could not open a window. Run this on the laptop itself, with a screen.")
    for s in shapes:
        win.add_geometry(s)
    win.get_render_option().point_size = camera["point_size"]
    view = win.get_view_control()
    view.set_lookat(camera["lookat"])
    view.set_front(camera["front"])
    view.set_up(camera["up"])
    view.set_zoom(camera["zoom"])
    return win


def main():
    args = parse_args()
    shapes, camera = build(args)
    print("Mouse: drag to rotate, Ctrl+drag to pan, wheel to zoom. +/- changes point size. Q closes the window.")
    title = f"ForestSim plot {args.plot}" + (f", tree {args.tree} slice" if args.tree is not None else "")
    win = open_window(shapes, camera, title)
    win.run()
    win.destroy_window()


if __name__ == "__main__":
    main()
