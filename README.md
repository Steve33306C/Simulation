# ForestSim

Simulation of a phone-mounted VL53L9CX lidar scanner that measures tree diameter (DBH) in plantations.
KIE3012 Integrated Design Project, Universiti Malaya.

## Status
| Stage | State |
| --- | --- |
| 1. Config, plot, walk, sensor, ray cache, pose error (refined 26 Dec) | Done, tests pass |
| 2. Calibration, measuring pipeline, E0 verification | Done, E0 passes |
| 3. Experiments E1-E9, figures, summary | Running |
| 4. 3D viewer | Not started |

There are no final accuracy results yet. Development trials look promising, but the pass marks are only judged by the
experiments in stage 3.

## Known limitations
- No distant trunks or canopy behind the trees yet, so mixed zones at trunk edges are cleaner than in a real forest.
  A background layer is planned for a later version.
- Results depend on assumed values. ARCore heading drift is a guess and is the first thing to measure on hardware.
- The full list and the hardware test list are in `docs/HOW_IT_WORKS.md`.

## Install (Windows, Python 3.11)
```
py -3.11 -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
```

## Run
```
.venv\Scripts\python -m pytest                          # all checks
.venv\Scripts\python -m experiments.check_stage1        # quick look, writes results/checks/stage1.png
.venv\Scripts\python -m experiments.check_stage2        # one full trial, writes results/checks/stage2.png
.venv\Scripts\python -m forestsim.config                # regenerate docs/PARAMETERS.md
```
Ray-cast results are kept in `cache/` (about 100 MB per plot). It is safe to delete.

## Experiments (stage 3)
```
.venv\Scripts\python -m experiments.run_experiment E8 E9    # or: all. Add --workers N (default 2), or --plan to only count walks
.venv\Scripts\python -m experiments.report                  # writes results/SUMMARY.md and results/figures/
```
- All experiments together take many hours. Finished trials are kept in `cache/trials`, so a stopped run continues where
  it was. Delete that folder if you change the code, because it only notices changed settings.
- Each process needs about 1 GB of free memory. E5 needs up to 2 GB and always runs one at a time.
- Settings are in `configs/experiments/`. Per-tree results are in `results/<id>/trees.csv`.

## 3D viewer for stage 1
A debug tool that opens a window on the laptop. It uses ground truth, so it is not part of the measuring pipeline.
```
.venv\Scripts\python -m experiments.view_stage1                              # whole plot, frames 1000 to 1299
.venv\Scripts\python -m experiments.view_stage1 --pose est --color tree       # estimated pose, one colour per tree
.venv\Scripts\python -m experiments.view_stage1 --tree 7                      # slice of tree 7 at 1.3 m, from above
.venv\Scripts\python -m experiments.view_stage1 --tree 7 --pose est           # the same slice, smeared by pose drift
.venv\Scripts\python -m experiments.view_stage1 --tree 7 --no-sensor-errors   # the same slice from a perfect sensor
```

| Option | Meaning | Default |
| --- | --- | --- |
| `--plot N` | Plot number. A new plot takes about 20 s the first time | 0 |
| `--frames A:B` | Show frames A to B-1 | 1000:1300, or the whole walk with `--tree` |
| `--pose true` or `est` | Place points with the true or the phone's estimated pose | true |
| `--color range` or `tree` | Colour points by distance or by tree | range |
| `--fov-frame N` | Frame at which to draw the field of view | middle of `--frames` |
| `--tree N` | Show only this tree's 1.3 m slice, from above, with its true outline | off |
| `--no-sensor-errors` | Turn all sensor error layers off. Pose errors are set by `--pose` | off |

- **Colours:** trunks go from light to dark green with true DBH. The true path is blue, the estimated path orange,
  the field of view black. The terminal prints the scale values.
- **Points:** the whole-plot view shows every valid point. The slice shows only points the pipeline keeps.
- **Mouse:** drag to rotate, Ctrl+drag to pan, wheel to zoom. `+` and `-` change point size, `Q` closes the window.

## Where to look
- `SIMULATION_PLAN.md`: the specification, experiments and pass marks.
- `docs/HOW_IT_WORKS.md`: how it works, and design decisions (these take priority over the plan where they differ).
- `docs/PARAMETERS.md`: every parameter with its source, and the list to be measured on hardware.
- `docs/DS_vl53l9cx.pdf`: sensor datasheet.
