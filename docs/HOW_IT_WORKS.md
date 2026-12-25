# How ForestSim works

Plain-language explanation for the team. It grows as each stage is built.

## What is built so far (stage 1)

1. **Plot** (`plot_gen.py`): makes a block of trunks with random size, shape, taper, lean and bark, and
   measures each one's true DBH the way a tape would.
2. **Walk** (`trajectory.py`): moves the device through 5 lanes, sweeping it, with a small walking wobble.
3. **Sensor** (`sensor.py`): splits each of the 54 x 42 zones into 16 rays and merges them into what the chip
   would report: a distance, a signal strength and, if there is one, a second surface. It then adds noise,
   offsets, missing returns and random outliers. Each can be switched off.
4. **Ray cache** (`raycache.py`): finding what each ray hits is slow, so it is done once per plot and saved.
   Which tree was hit is saved in a separate file that the measuring pipeline must never open.
5. **Phone pose** (`pose.py`): turns the true path into the slightly wrong path the phone would report.
6. **First pipeline step** (`pipeline/preprocess.py`): decides which zones to trust, then turns distances into
   3D points, as ST's software does on the phone side.

`python -m experiments.check_stage1` runs all of these and draws `results/checks/stage1.png`.
`python -m experiments.view_stage1` shows the same data in 3D (options in the README). Both are debug tools that
use ground truth; the measuring pipeline never uses them.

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

### D3. Heading drift: scale error cancels, noise and bias do not
- **Decision (team, 26 Dec 2026):** three parts, added up over the walk:
  1. gyro scale-factor error: the gyro reads every turn slightly too large or too small. One value per walk,
     evenly drawn within +/-0.5% (assumed), times the signed turn. Turning back cancels this part;
  2. gyro noise ("angle random walk"): 0.0028 deg/sqrt(s), from ST's figure for a similar gyro;
  3. a slowly wandering gyro bias ("bias instability"): 0.005 deg/s over about 100 s. Assumed, because ST
     does not publish a value.
- Parts 2 and 3 are random and stay after turning back, as in a real IMU.
- **Pessimistic mode** (`layers.heading_turn_random`, off by default): adds a random error of 0.01 degrees for
  every degree turned, in any direction. It was the default in the first version.
- **Effect:** heading error at the end of the 197 m walk (std over 100 seeds) went from 2.11 to 1.52 degrees.
  With the pessimistic mode on as well it is 2.28 degrees.
- **Conservative:** real AR tracking also sees the scene through the camera, which would limit heading drift
  further.
- A wrong heading also bends the reported path, as in a real tracker.
- Only heading drifts. Gravity keeps roll and pitch in check, so they get jitter only.

### D4. The string follows the bark; DBH comes from the cross-section area
- **Decision (team):** the algorithm's outline should stick to the bark, including the grooves, and not
  bridge them like a diameter tape. DBH is derived from the area inside that outline.
- **In the pipeline (estimator B, replaces the plan's perimeter / pi):** fit a smooth closed curve through the
  points, measure its area A, then DBH = sqrt(4A / pi). Area suits noisy data: a bump outwards and a dent
  inwards cancel, while both make a perimeter longer.
- **Two ground truths:** `true_dbh` is a tape's girth / pi at 1.3 m, bridging the grooves (convex hull).
  `true_area_dbh` is sqrt(4A / pi) of the true cross-section. Every estimator is reported against both.
- **Tape is primary, and decides H1,** because FRIM's method and the allometric equations use tape DBH. The area
  truth supports a separate claim: the device can measure true cross-sectional area, which a tape cannot.
- **Consequence:** even with a perfect scan the area DBH is slightly smaller than the tape DBH: 0.4 mm on
  average, at most 1.1 mm (467 simulated trunks). This is reported, not corrected.

### D5. Sensor noise adjusted for exposure time
- **Decision (team):** the datasheet's 1.2 mm noise (Table 31, outdoor cloudy, below 2 m) was measured at
  10 ms exposure, but the device uses 6 ms. Scale by sqrt(10/6) to about 1.55 mm. The same factor applies
  to the 0.2% figure at 2 m and beyond. Source: datasheet value with an assumed scaling.
- The firmware also runs the chip in ultra-low-power mode. The datasheet's 54 x 42 figures were not measured in
  that mode as far as we can tell, so real noise may differ. To be measured on the board.

### D6. The sensor reports, the pipeline decides
- **Decision (team, 26 Dec 2026):** the simulated chip outputs range images, not points and not quality verdicts.
  Per zone it gives the range, a signal strength (share of rays on the reported surface x mean incidence
  cosine) and a second return when another surface fills at least 25% of the zone.
- **The pipeline** drops zones with signal below 0.25 or with a second return. These are our choices.
- The signal does not fade with distance, unlike a real one.
- **`mean` rule:** it stands for a chip that cannot tell surfaces apart, so it never reports a second return. This
  keeps it the worst case for trunk edges.

### D7. Uncalibrated offset and scale share one limit
- **Decision (team, 26 Dec 2026):** the datasheet limits the total error, so offset and scale are drawn separately
  and then shrunk together until |offset + scale x r| is within 7 mm below 1 m and 0.5% of range from 1 m,
  everywhere from 0.5 to 3.5 m.

### D8. Bark ridges run along the trunk
- **Decision (team, 26 Dec 2026):** bark is smooth over about 3 cm around the trunk and 30 cm along it (assumed), so
  the bark at 1.30 m and 1.35 m is nearly the same. Total relief is still 2-4 mm.

### D9. Arc coverage needs 3 points per 5 degrees
- A single stray point should not count as seeing that side of a trunk. A 5 degree bin counts as covered
  only with at least 3 points in the slice. Set before any DBH result was seen.

### D10. Implementation choices (simplest option that keeps the plan's intent)
- The ray cache stores what each zone reports under the chosen mixing rule, not all 16 sub-rays. It is smaller
  (about 100 MB per plot). Changing the rule makes a new cache file.
- Rays that hit something beyond the 8 m maximum range return nothing.
- Zones are evenly spaced in angle. Movement during one 6 ms exposure is ignored.
- Every third frame is used by default.

## Known limitations
- **Clean trunk edges (R7, deferred):** there are no distant trunks or canopy behind the trees, so trunk edges are
  often seen against empty space. Mixed edge zones are therefore cleaner than in a real forest, and results at
  trunk edges are optimistic.
- Flat ground, no undergrowth and no rain or wet bark.
