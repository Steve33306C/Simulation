# How ForestSim works

Plain-language explanation for the team. It grows as each stage is built.

## What is built so far (stage 1)

1. **Plot** (`plot_gen.py`): makes a block of trunks with random size, shape, taper, lean and bark, and
   measures each one's true DBH the way a tape would.
2. **Walk** (`trajectory.py`): moves the device through 5 lanes, sweeping it, with a small walking wobble.
3. **Sensor** (`sensor.py`): splits each of the 54 x 42 zones into 16 rays, merges them into one distance as
   the chip would, then adds noise, offsets, missing returns and random outliers. Each can be switched off.
4. **Ray cache** (`raycache.py`): finding what each ray hits is slow, so it is done once per plot and saved.
   Which tree was hit is saved in a separate file that the measuring pipeline must never open.
5. **Phone pose** (`pose.py`): turns the true path into the slightly wrong path the phone would report.

`python -m experiments.check_stage1` runs all of these and draws `results/checks/stage1.png`.

## Design decisions

Agreed with the team on 25 Dec 2026, before any DBH result was seen.
Where these differ from `SIMULATION_PLAN.md`, these take priority.

### D1. Five lanes, sweeping the device across both rows
- **Decision (team):** keep the plan's 5 lanes for 4 rows. In the lanes between two rows, sweep the
  device from one side to the other so both rows are scanned in one walk. In the two outer lanes,
  face the only row there is.
- **Default sweep (assumed):** a smooth swing of +/-90 degrees from the walking direction at 0.2 Hz.
  It slows down naturally at each side, where the trunks are. Both values are configurable.
- **Benefit:** about 1.2 h of walking per hectare before turns, against about 2.4 h for two passes per lane.
- **Known risk:** from the lane centre, trunks are about 2.9 m away. Plan section 1.4 puts the practical
  limit for a 20 cm trunk at 1.5-2 m. At 2.9 m such a trunk is only about 3.9 zones wide before edge
  zones are dropped, so small trees may fail. Results will be reported by DBH class, as they come out.

### D2. Position drift is random AR tracking drift
- **Decision (team):** drift is what remains after ARCore/ARKit fuses camera and IMU, not raw IMU drift,
  and it is random: walking back does not undo it.
- **Model:** the phone's velocity error wanders randomly, with a typical size of 1% of walking speed per
  horizontal axis, and changes direction over about 10 m. The error builds up as it is added over the walk:
  typically about 3 cm per axis over the 3 m spent passing a tree, and about 22 cm over 35 m.
- Source: assumed; swept in E4. A benchmark of phone AR systems (arXiv 2207.06780) reports about 0.02 m of
  drift per second for ARKit, the steadiest one tested, so 1% may be optimistic.
- What damages DBH is the relative error between frames that see the same trunk, not absolute drift.

### D3. Heading drift is random and never resets
- **Decision (team):** heading drift behaves like a real gyro. Pointing the phone back at the same spot does
  not bring the error back to zero. (This replaces an earlier idea based on net rotation, which did.)
- **Model:** three random parts are added up over time:
  1. turning: every 1 degree turned, in any direction, adds a random error of typically 0.01 degree. Because
     each is random, they partly average out: 180 degrees adds about 0.13 degrees, not 1.8;
  2. gyro noise ("angle random walk"): 0.0028 deg/sqrt(s), from ST's figure for a similar gyro;
  3. a slowly wandering gyro bias ("bias instability"): 0.005 deg/s over about 100 s. Assumed, because ST
     does not publish a value.
- A wrong heading also bends the reported path, as in a real tracker.
- Only heading drifts. Gravity keeps roll and pitch in check, so they get jitter only.

### D4. The string follows the bark; DBH comes from the cross-section area
- **Decision (team):** the algorithm's outline should stick to the bark, including the grooves, and not
  bridge them like a diameter tape. DBH is derived from the area inside that outline.
- **In the pipeline (estimator B, replaces the plan's perimeter / pi):** fit a smooth closed curve through the
  points, measure its area A, then DBH = sqrt(4A / pi). Area suits noisy data: a bump outwards and a dent
  inwards cancel, while both make a perimeter longer.
- **Ground truth is unchanged in kind:** a tape's girth / pi at 1.3 m, with the tape bridging the grooves
  (convex hull), because FRIM's tape is what we are compared against.
- **Consequence:** the area DBH is slightly smaller than the tape DBH even with a perfect scan: 0.4 mm on average, at most 1.1 mm (467 simulated trunks).
  This is reported, not corrected.

### D5. Sensor noise adjusted for exposure time
- **Decision (team):** the datasheet's 1.2 mm noise (Table 31, outdoor cloudy, below 2 m) was measured at
  10 ms exposure, but the device uses 6 ms. Scale by sqrt(10/6) to about 1.55 mm. The same factor applies
  to the 0.2% figure at 2 m and beyond. Source: datasheet value with an assumed scaling.

### D6. Implementation choices (simplest option that keeps the plan's intent)
- The ray cache stores the merged distance per zone under all three mixing rules, not all 16 sub-rays. It is
  smaller (about 140 MB per plot) and gives the same results.
- Zones are evenly spaced in angle. Movement during one 6 ms exposure is ignored.
- Every third frame is used by default.
- Uncalibrated offset and scale are drawn evenly within +/-7 mm and +/-0.5%.
