# ForestSim v1: Simulation Plan and Build Brief

KIE3012 Integrated Design Project (Universiti Malaya, 2026/2027)
Plan written: 25 Dec 2026. **Version 1 due: Monday 28 Dec 2026.**

This document is the single source of truth for building the v1 simulation. It holds the project context, what the simulation must prove, the models, the experiments, the pass marks and the deliverables. Code is written by Claude Code in this folder; the team cross-checks the result against this plan afterwards.

---

## 1. Project context

### 1.1 Problem
- FRIM (Forest Research Institute Malaysia) estimates forest carbon by measuring trees one at a time:
  - DBH (diameter at breast height, 1.3 m) with a diameter tape;
  - height with a hypsometer or laser rangefinder plus a distance tape.
- A survey can take up to about 2 weeks, and a species expert must be on site.
- FRIM still prioritises accuracy, so a faster tool must not be meaningfully worse than tape.

### 1.2 Scope decision: plantations first
- Plot area < 1 ha.
- Only trees with DBH > 20 cm are measured.
- About 3 species per plot.
- About 300 trees/ha, giving roughly 5.8 m spacing on a grid.

### 1.3 The device being simulated
- A phone-mounted scanner built around the ST VL53L9CX dToF lidar (54 × 42 zones, 55° × 42° field of view) on a small PCB with an STM32C552 MCU.
  - The board is based on the open-source [USB-LiDAR-VL53L9](https://github.com/RemiFM/USB-LiDAR-VL53L9).
  - It streams raw frames to the phone over USB-C. The host converts them to X, Y, Z using ST's transform library.
- The phone provides 6-DoF pose from AR tracking (ARCore/ARKit, camera + IMU).
- The user walks the planting lanes. The app fuses lidar frames with phone pose into a point cloud and measures each trunk's DBH from a cross-section at 1.3 m.

### 1.4 What earlier analysis established (do not re-derive, but do respect)
1. **DBH is measured by fitting the trunk surface, not by counting zones.**
   - Each zone is about 1° wide (3.5 cm at 2 m), but ranges are accurate to millimetres.
   - Fit a circle or contour to many 3D surface points.
   - Discard mixed "edge" zones that straddle trunk and background.
2. **A range bias of Δ changes the diameter by about 2Δ.** Calibration (offset + scale) against reference cylinders is mandatory.
3. **Resolution, not range, limits DBH scanning distance.** For a 20 cm trunk, about 1.5–2 m is the practical maximum (≥ 4 usable zones across the trunk after dropping edges).
4. **A one-sided view of a non-circular trunk measures local curvature, not diameter.** Measured with zero noise: a 76 cm trunk with 2% / 4.5% / 6.5% out-of-roundness gives −2.7 / −5.4 / −7.3 cm error from one side. Coverage of ≥ 240° of arc per tree is needed. This is the dominant error in one-sided scans.
5. **Stacking frames with a drifting pose smears the trunk and inflates the diameter.** Frame alignment (scan matching / ICP or an equivalent) is required. This is expected to be the main technical risk, and the simulation must quantify it.

### 1.5 Lessons from the team's earlier MATLAB simulation (kept outside this folder)
Keep:
- the ablation structure (one error source on at a time, then all together);
- datasheet-based sensor parameters.

Fix in v1:
- It simulated rainforest, not plantations, with a one-sided single pass at 1 m/s.
- The pipeline used **ground-truth tree positions** to group points. Forbidden here.
- Pose was "true pose + noise" with no frame alignment, so stacking failed by construction.
- Each scenario was a single random run on 10 trees. Use Monte Carlo instead.
- Truth was the nominal radius, not girth/π (see §4.1).
- Several error magnitudes were invented without sources. Every parameter here needs a source tag (§9).
- There was no calibrated-vs-uncalibrated comparison.

---

## 2. What v1 must prove

A simulation cannot prove the device works. It proves a **conditional** claim:

> *If* the sensor performs as its datasheet states and the phone pose error is within stated limits, *then* the method measures DBH to stated accuracy; *and* here are the hardware tolerances required for that.

The tolerances (H2) become the specifications that the hardware tests must verify.

### 2.1 Hypotheses and pass marks (fixed before running; do not tune after seeing results)

| ID | Claim | Pass mark |
| --- | --- | --- |
| H1 Accuracy | In a plantation block, with a calibrated sensor and frame alignment, per-tree DBH error is small | Mean bias ≤ 5 mm **and** ≥ 90% of trees within ±5% of true DBH |
| H2 Tolerances | We know the hardware limits for H1 to hold | Report the maximum allowable values of: pose drift/alignment error, residual range bias, range scale error, scanning distance. Also report the minimum points per tree. Each is found as the point where H1 fails in a sweep |
| H3 Coverage | Two-sided lane walking captures enough of every trunk | ≥ 95% of trees detected and measured; ≥ 240° of arc achieved for ≥ 95% of trees |
| H4 Efficiency | The protocol is fast | Extrapolated walking time ≤ 2.5 h per hectare |

Plot-level biomass (H5) is **out of scope for v1** (see §11).

---

## 3. Architecture

### 3.1 Principle: headless engine and a separate viewer
- The simulator core runs with no graphics, so it can run hundreds of Monte Carlo trials quickly.
- A run can be **exported** to a data file. A **browser viewer** (three.js) replays it in 3D.
- Never put rendering in the main simulation loop.

### 3.2 Language and dependencies
- **Python 3.11** (Windows laptop; Open3D wheels support it).
- Dependencies:
  - `numpy`, `scipy`, `open3d` (ray casting, ICP, KD-trees), `scikit-learn` (DBSCAN);
  - `matplotlib` (figures), `pyyaml` (configs), `tqdm`, `pytest`.
- Keep the dependency list short. Pin versions in `requirements.txt`.

### 3.3 Folder structure (create inside this Simulation folder)
```
Simulation/
  SIMULATION_PLAN.md        <- this file
  CLAUDE.md                 <- short rules for Claude Code
  README.md                 <- how to install, run, view (write at the end)
  requirements.txt
  docs/
    DS_vl53l9cx.pdf         <- sensor datasheet (source for parameters)
    PARAMETERS.md           <- generated/maintained parameter table with sources
    HOW_IT_WORKS.md         <- plain-language explanation of the pipeline for the team
  configs/
    default.yaml            <- all parameters, each with value + source tag
    experiments/*.yaml      <- one file per experiment (overrides only)
  forestsim/
    __init__.py
    config.py               <- load/merge YAML, validate, seed handling
    plot_gen.py             <- plantation block + trunk meshes + ground truth
    trajectory.py           <- walking path, timing, device orientation
    sensor.py               <- VL53L9CX zone model (sub-rays, mixing, noise, bias)
    pose.py                 <- phone AR pose error model (drift + jitter)
    raycache.py             <- cache clean ray hits per (plot, trajectory)
    pipeline/
      preprocess.py         <- edge/mixed-zone rejection, range gating
      detect.py             <- trunk detection by clustering (no ground truth)
      register.py           <- frame/pass alignment (ICP or equivalent)
      fit.py                <- slice extraction, circle fit, perimeter estimate
    calibration.py          <- simulated pipe calibration (offset + scale)
    metrics.py              <- error stats, detection, arc coverage, timing
    export_viewer.py        <- write a run to viewer data
  experiments/
    run_experiment.py       <- CLI: python -m experiments.run_experiment configs/experiments/E4.yaml
    E0_verification.py ... E8_full_realistic.py (or a single runner + configs)
  viewer/
    index.html
    app.js
    data/                   <- exported runs (run_<name>.js)
  results/
    <experiment>/           <- CSV of per-tree results, summary JSON, PNG figures
    SUMMARY.md              <- headline results vs pass marks (auto-generated)
  tests/
    test_verification.py    <- E0 checks, must pass before other experiments
```

---

## 4. Models

### 4.1 Plantation block and trunks (`plot_gen.py`)
- **Layout (default):**
  - 4 tree rows × 6 trees = 24 trees on a 5.8 m × 5.8 m grid (≈ 300 trees/ha).
  - Small random position jitter (σ ≈ 0.2 m) and occasional missing trees (configurable).
  - Flat ground at z = 0 in v1.
- **DBH distribution:** 20–45 cm (configurable; e.g. truncated normal, mean 30 cm, sd 6 cm).
- **Trunk surface model:**
  - Radius as a function of angle θ and height z, built as a triangle mesh (≥ 72 segments around, about 5 cm vertical steps from 0 to 4 m; the trunk can be capped above the sensor's view):
    ```
    r(θ, z) = R0 · (1 + e·cos(2(θ − φ)) + Σ_{k=3..5} a_k·cos(k(θ − φ_k))) · (1 − τ·(z − 1.3)) + bark(θ, z)
    ```
  - Out-of-roundness e: 0–5% (plantation trees are rounder than rainforest; **source tag: assumed, to be replaced with literature**).
  - Small higher harmonics a_k: ≤ 1% each.
  - Taper τ: 0.5–2% of radius per metre.
  - Lean: 0–2°, with random direction.
  - Bark roughness: 2–4 mm random height field.
- **Ground truth DBH = girth / π** at z = 1.3 m (the perimeter of the cross-section, computed numerically from the model). This is what a diameter tape measures. Also store the nominal 2·R0 and the min/max calipers for reference.
- Optional for v1 (cut first if short of time): undergrowth clutter (thin vertical stems, leaf blobs) and ground slope.

### 4.2 Walking trajectory (`trajectory.py`)
- **Default protocol:**
  - Walk every lane between rows **and** both outer edges, so every tree is passed on two sides (5 lanes for 4 rows), in a serpentine path.
  - Speed 0.4 m/s; device height 1.3 m.
  - The device faces sideways towards one row by default, with a configurable slow yaw sweep (e.g. ±30° at 0.2 Hz) to see trunks from ahead and behind.
  - Configurable: lateral offset from the lane centre, one-sided vs two-sided, full loop around single trees.
- Small gait effects: vertical bob (±2–4 cm at about 1.8 Hz), roll/pitch wobble of a few degrees.
- Frame rate 35 fps (repo-validated config). For Monte Carlo runs a frame decimation factor is allowed (e.g. use every 3rd frame); report it.
- **Note for registration:** each lane sees a trunk over a range of viewing directions (ahead → beside → behind). The surface seen from one lane can span well over 180°, so passes on opposite sides overlap at the trunk flanks. Registration should exploit that overlap plus neighbouring trunks. Report the achieved arc coverage per tree.

### 4.3 Sensor model: VL53L9CX (`sensor.py`)
Use precision mode 54 × 42 as the baseline profile. Ambient mode is a configurable alternative.

| Parameter | Value | Source |
| --- | --- | --- |
| Zones | 54 × 42 | Datasheet |
| Field of view | 55° × 42° (≈ 1.02° × 1.0° per zone) | Datasheet Table 3 |
| Frame rate | 35 fps, 6 ms exposure | USB-LiDAR-VL53L9 firmware (validated config) |
| Min range | 50 mm (precision), 450 mm (ambient) | Datasheet Table 22 |
| Max range, 17% grey target | 8.8 m indoor, 8.0 m outdoor cloudy (precision); 6.0 m outdoor sunny (ambient) | Datasheet Tables 23–24 |
| Accuracy (bias), 17% target, precision mode | < 8 mm (< 1 m, indoor), < 7 mm (< 1 m, cloudy); < 0.5% of distance (≥ 1 m) | Datasheet Table 27 |
| Precision (noise σ), 17% target, precision mode, outdoor cloudy | < 1.2 mm (< 2 m); < 0.2% of distance (≥ 2 m) | Datasheet Table 31 |
| Pixel-to-pixel offset (fixed pattern) | < 4.5 mm at 1 m (precision 54 × 42) | Datasheet Table 35 |
| Thermal drift | ±0.1 mm/°C | Datasheet §8.4.2 note |

**Zone model:**
1. Each zone is a cone of about 1°. Cast **n × n sub-rays** per zone (default 4 × 4; configurable 3–10) with Open3D `RaycastingScene`.
2. Combine sub-ray hits into one zone range with a configurable rule:
   - `first_peak` (default): cluster sub-ray depths; report the nearest cluster with enough weight;
   - `mean`: area-weighted mean of all hits (worst case for mixed edges);
   - `strongest_peak`: the cluster with the most sub-rays.

   **Source tag: assumed.** The real sensor does on-chip histogram processing with multi-target support; the exact rule is unknown. Run E2 under both `first_peak` and `mean` to bound the effect.
3. Mixed-zone flag: if sub-ray depths span more than a threshold (e.g. 5 cm), mark the zone low-confidence. The pipeline may use this flag, mimicking the sensor's confidence map.
4. **Error layers** (each switchable for ablation):
   - temporal noise σ(r) from Table 31;
   - per-zone fixed offset, drawn once per device from Table 35;
   - global offset b and scale s (the "calibration error"): uncalibrated draws within the Table 27 limits, calibrated uses the residual after §4.5;
   - thermal drift (ΔT × 0.1 mm/°C, default ΔT = +5 °C vs calibration);
   - dropouts: probability rising near max range and at grazing incidence (> 75° from the surface normal), assumed;
   - outliers: 0.5–1% random returns (assumed).
5. Output per frame: range image 54 × 42, validity mask, confidence/mixed flag, and points in the sensor frame.

### 4.4 Pose model: phone AR tracking (`pose.py`)
True pose comes from the trajectory. The **estimated** pose used by the pipeline is:
- the true pose, plus
- slow drift: position random walk proportional to distance walked (`drift_pct` of distance) and heading drift (`yaw_drift_deg_per_m`), plus
- per-frame jitter (position σ in mm, rotation σ in degrees), plus
- an optional time offset between lidar and pose (sync error, ms) and a fixed lidar-to-phone extrinsic error (mm, degrees).

All values are **swept**, not fixed, because real forest ARCore performance is unknown. Default "realistic" guesses (source tag: assumed):
- drift 1% of distance;
- jitter 2 mm / 0.1°;
- sync 2 ms;
- extrinsic error 2 mm / 0.3°.

### 4.5 Calibration (`calibration.py`)
- Simulate the bench calibration:
  - scan virtual PVC pipes of known diameter (e.g. 110, 160 and 200 mm) at 1.0, 1.5, 2.0 and 3.0 m with the same sensor model;
  - fit range offset b and scale s by least squares, then apply the correction to all field data.
- The calibration itself uses noisy data, so its residual is realistic.
- E6 compares calibrated vs uncalibrated.

### 4.6 Ray-cast caching (performance, `raycache.py`)
- Geometry hits depend only on the **true** pose and the plot. Sensor noise, bias, calibration and pose-estimate errors do not change which surfaces are hit.
- So: ray-cast once per (plot, trajectory, sub-ray setting) and cache the clean sub-ray depths and hit IDs (hit IDs are for metrics only). Monte Carlo trials over noise and pose errors then reuse the cache cheaply.
- Use, for example, 10 random plots × 10–30 noise/pose seeds per configuration.
- Target: one full trial ≤ 30 s on a laptop. Use multiprocessing for sweeps.

---

## 5. Processing pipeline (`pipeline/`): the algorithm the device would really run

**Rule: the pipeline must never read ground truth** (tree positions, radii, hit IDs, true pose). Ground truth is used only in `metrics.py`.

1. **Preprocess:** drop invalid zones, zones flagged mixed/low-confidence, and ranges outside [min, max_fit_range]. Default max_fit_range is 3.5 m (configurable; distance is swept in E3).
2. **To world frame:** transform points with the **estimated** pose.
3. **Detect trunks:**
   - take points in a height band around breast height (e.g. 1.0–1.6 m above the ground; ground is z = 0 in v1, or estimate it from low points);
   - project to XY and cluster with DBSCAN;
   - keep clusters whose size and shape fit a trunk;
   - assign points to tree candidates, persistently across passes.
4. **Register (align views):**
   - correct the estimated pose so that views of the same trunks from different times and passes agree;
   - baseline method: ICP (point-to-plane, Open3D) of each pass segment against the growing map, using several trunks and the 0.5–2.5 m trunk band, with outlier rejection;
   - an alternative may be added if it works better (e.g. joint optimisation of per-pass offsets with trunk models), but must be documented in HOW_IT_WORKS.md;
   - registration can be switched off for E4 comparison.
5. **Fit:** for each tree, take the slice z ∈ [1.25, 1.35] m (configurable), with points from all passes after registration.
   - Estimator A: robust circle fit (Taubin, then reweighting/RANSAC).
   - Estimator B: perimeter of the closed cross-section (e.g. fit a smooth periodic radius function r(θ) around the circle centre, integrate the perimeter, divide by π). Needs adequate arc coverage; flag trees below 240°.
   - Report both estimators. The headline uses estimator B when coverage is ≥ 240°, otherwise A, with a flag.
6. **Outputs per tree:** estimated DBH (A and B), arc coverage (degrees), point count, mean scan distance, flags.

---

## 6. Metrics (`metrics.py`)
- Match detected trees to true trees **after** the pipeline finishes (nearest within 0.5 m). Count:
  - missed trees;
  - false detections;
  - per-tree error: est − true (mm) and (est − true)/true (%).
- Summary per configuration over all trials:
  - mean bias (mm), RMSE (mm), median absolute error;
  - % of trees within ±5%;
  - 95% interval of the bias (bootstrap over plots);
  - detection rate, % of trees with ≥ 240° coverage.
- Walking time: path length / speed; extrapolate to per-hectare time.
- **Pass/fail is evaluated automatically against §2.1** and written to `results/SUMMARY.md`.

---

## 7. Experiments
Each experiment has a config in `configs/experiments/` and writes to `results/<id>/`. Default trials: ≥ 100 per configuration (e.g. 10 plots × 10 seeds), unless stated.

| ID | Purpose | What varies | Key output |
| --- | --- | --- | --- |
| **E0 Verification** (pytest, must pass first) | Prove the simulator and fitter are correct | (a) Perfect cylinder, no noise, full coverage → DBH error < 0.5 mm. (b) Noise only → circle-fit scatter agrees with Monte Carlo of the analytic expectation within 20%. (c) Ellipse with known girth → estimator B within 1 mm at full coverage. (d) Range offset Δ only → DBH bias ≈ −2Δ (sign by convention). (e) Pipeline does not import or read ground truth (static check) | Pass/fail table |
| **E1 Ideal baseline** | The method's floor | All sensor/pose errors off; trunk shape on | Bias, RMSE |
| **E2 Ablation** | Which error dominates | One layer on at a time: noise, fixed pattern, offset/scale (uncalibrated), thermal, mixed pixels (`first_peak` and `mean`), dropouts, pose drift, jitter, sync, extrinsic | Error budget bar chart |
| **E3 Distance sweep** | Best walking distance | Lateral distance to trees 1.0–3.5 m (0.25 m steps) | DBH error and detection vs distance, split by DBH class |
| **E4 Pose drift sweep (key figure)** | Tolerance for H2 | Drift 0–3% of distance; jitter 0–10 mm; registration ON vs OFF | Curves of % within ±5% and bias vs drift; read off the threshold |
| **E5 Coverage** | Justify the walking protocol | One-sided pass vs two-sided lanes vs full loop around each tree; yaw sweep on/off | Error vs achieved arc coverage |
| **E6 Calibration** | Justify calibration | Uncalibrated vs calibrated; residual bias sweep 0–10 mm; scale error 0–1% | Bias vs residual offset; threshold for H2 |
| **E7 Points per tree** | Minimum data for H2 | Frame decimation / walking speed 0.2–1.0 m/s | Error vs points in slice |
| **E8 Full realistic** | Headline result for H1, H3, H4 | All layers on at "realistic" defaults, calibrated, registration on, two-sided | Headline table vs pass marks; per-tree scatter (est vs true); error histogram |

---

## 8. Figures to produce (`results/figures/`)
1. Error budget (E2): contribution of each error source.
2. DBH error and detection vs scanning distance (E3).
3. **% within ±5% and bias vs pose drift, registration on/off (E4)**, with the H1 line and the tolerance marked.
4. Error vs arc coverage, one-sided vs two-sided vs loop (E5).
5. Bias vs residual calibration offset (E6).
6. Error vs points per slice (E7).
7. Estimated vs true DBH scatter with ±5% band; error histogram (E8).
8. Top-down map of one plot: true trunks, path, detected trunks coloured by error (E8).

Style: clear axis labels with units, the pass mark drawn as a line, sample size in the caption.

---

## 9. Parameter traceability (`docs/PARAMETERS.md`)
- Every parameter in `configs/default.yaml` carries: `value`, `unit`, `source` (one of `datasheet:<table>`, `repo:<file>`, `literature:<ref>`, `measured:<test>`, `assumed`) and a short note.
- `docs/PARAMETERS.md` is generated from the YAML so they never disagree.
- Assumed values must appear in a separate list ("to be replaced by measurement"). This list becomes the hardware test plan.

---

## 10. 3D viewer (`viewer/`)
**Goal:** watch a run in 3D in a browser, for team understanding and presentations.

- `export_viewer.py` writes a run to `viewer/data/run_<name>.js` as `window.RUN_DATA = {...}`. A script file (not fetched JSON) lets `index.html` open by double-click from disk.
- Keep each export < 50 MB: decimate frames for display (e.g. every 5th), quantise coordinates to mm, store points as typed arrays (base64).
- **Contents of a run export:**
  - ground plane and plot bounds;
  - trunks (parametric description or low-poly meshes) with true DBH;
  - true path and estimated path;
  - per displayed frame: device pose, field-of-view frustum, that frame's points (coloured valid/mixed/dropped);
  - accumulated map points (before and after registration);
  - per tree: fitted circle at 1.3 m, estimated vs true DBH, error %, arc coverage.
- **Viewer features** (three.js from cdnjs or jsdelivr; no build step):
  - orbit/pan/zoom camera; play/pause; timeline slider; speed control;
  - layer toggles: true trunks, path, FoV frustum, current frame points, accumulated points (raw vs registered), fitted circles;
  - fitted circles coloured green / amber / red by |error| (< 2%, 2–5%, > 5%);
  - click a tree → panel with true DBH, estimated DBH (A and B), error, arc coverage, point count;
  - a small legend and the run's config summary.
- Also produce 3–5 PNG stills of key moments for slides (via matplotlib top-down plots, or by documenting how to screenshot the viewer).

---

## 11. Out of scope for v1 (planned for later versions)
- Plot-level biomass and the height pipeline (H5): v2.
- Camera-based object recognition to remove unwanted data (e.g. people walking through the scan), and species identification: later version. Design the pipeline so a "point filter" stage can be inserted after preprocessing.
- Undergrowth, sloped terrain, rain/wet bark, and sunlight-dependent range loss: v2 unless time allows.
- Background of distant trunks and a canopy layer (R7), so that trunk edges are not seen against empty space. Until then this is a known limitation: mixed edge zones are cleaner than in a real forest.
- Real sensor data validation: after the evaluation board arrives. Measured noise/bias then replaces the datasheet values, and the experiments are rerun.

---

## 12. Schedule to Monday

| When | Work | Done when |
| --- | --- | --- |
| Fri | Setup, config system, plot generator (trunk meshes, girth truth), trajectory, sensor model, ray cache | A plot renders in a quick matplotlib/Open3D check; ray-cast frame looks right |
| Sat | Verification tests (E0); pose model; pipeline (preprocess, detect, register, fit); calibration | E0 passes; a single full trial produces per-tree results |
| Sun | Experiments E1–E8; figures; SUMMARY.md with pass/fail | All figures generated from ≥ 100 trials each |
| Mon | Viewer + export; PARAMETERS.md; HOW_IT_WORKS.md; README | Viewer opens by double-click and replays E8 |

**If short of time, cut in this order:**
1. E7;
2. ambient-mode profile;
3. the `strongest_peak` rule;
4. the yaw-sweep variants in E5;
5. viewer extras beyond play/slider/toggles.

**Never cut:** E0, E4 (drift sweep), E5 (coverage), E6 (calibration), E8.

---

## 13. Honesty rules for results
- Report results as they come out, even if pass marks fail. A failed pass mark with a clear tolerance is still a useful finding.
- Do not change pass marks, ground-truth definition or parameters after seeing results without writing the change and the reason in `results/SUMMARY.md`.
- Always state the sample size, the frame decimation, the sub-ray count and which parameters are assumed.
- State the limits clearly: the simulation does not show real outdoor range on dark/wet bark, real ARCore drift under canopy, or human scanning behaviour.
