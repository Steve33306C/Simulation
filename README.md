# ForestSim

Simulation of a phone-mounted VL53L9CX lidar scanner that measures tree diameter (DBH) in plantations.
KIE3012 Integrated Design Project, Universiti Malaya.

## Status
| Stage | State |
| --- | --- |
| 1. Config, plot, walk, sensor, ray cache, pose error (refined 26 Dec) | Done, tests pass |
| 2. Calibration, measuring pipeline, E0 verification | Next |
| 3. Experiments E1-E8, figures, summary | Not started |
| 4. 3D viewer | Not started |

There are no DBH accuracy results yet.

## Known limitation
There are no distant trunks or canopy behind the trees yet, so mixed zones at trunk edges are cleaner than in a
real forest. A background layer is planned for a later version.

## Install (Windows, Python 3.11)
```
py -3.11 -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
```

## Run
```
.venv\Scripts\python -m pytest                          # all checks
.venv\Scripts\python -m experiments.check_stage1        # quick look, writes results/checks/stage1.png
.venv\Scripts\python -m forestsim.config                # regenerate docs/PARAMETERS.md
```
Ray-cast results are kept in `cache/` (about 100 MB per plot). It is safe to delete.

## Where to look
- `SIMULATION_PLAN.md`: the specification, experiments and pass marks.
- `docs/HOW_IT_WORKS.md`: how it works, and design decisions (these take priority over the plan where they differ).
- `docs/PARAMETERS.md`: every parameter with its source, and the list to be measured on hardware.
- `docs/DS_vl53l9cx.pdf`: sensor datasheet.
