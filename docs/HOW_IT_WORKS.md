# How ForestSim works

Plain-language explanation for the team. It grows as each stage is built.

## The simulated device (stage 1)

1. **Plot** (`plot_gen.py`): makes a block of trunks with random size, shape, taper, lean and bark, and
   measures each one's true DBH the way a tape would.
2. **Walk** (`trajectory.py`): moves the device through 5 lanes, sweeping it, with a small walking wobble.
3. **Sensor** (`sensor.py`): splits each of the 54 x 42 zones into 16 rays and merges them into what the chip
   would report: a distance, a signal strength and, if there is one, a second surface. It then adds noise,
   offsets, missing returns and random outliers. Each can be switched off.
4. **Ray cache** (`raycache.py`): finding what each ray hits is slow, so it is done once per plot and saved.
   Which tree was hit is saved in a separate file that the measuring pipeline must never open.
5. **Phone pose** (`pose.py`): turns the true path into the slightly wrong path the phone would report.

`python -m experiments.check_stage1` runs all of these and draws `results/checks/stage1.png`.
`python -m experiments.view_stage1` shows the same data in 3D (options in the README). Both are debug tools that
use ground truth; the measuring pipeline never uses them.

## Measuring the trees (stage 2)

**What the pipeline is given.** Only a `DeviceOutput` (`device.py`): the lidar's range images, the phone's estimated
pose and the timestamps. It is built in one place (`simulate.py`). Tests check that it holds no truth and that the
pipeline refuses anything else.

**Before going to the forest: calibration** (`calibration.py`). The sensor scans PVC pipes of known size at known
distances. Comparing measured with expected distances gives a range offset and scale, which are then removed from
all field data. This brings the range error at 3 m from about 7 mm down to about 0.8 mm.

**In the pipeline** (`pipeline/run.py`):
1. **Choose zones and make points** (`preprocess.py`): keep zones with a good signal and no second surface, then
   turn distances into 3D points with the phone's pose.
2. **Coarse alignment** (`register.py`): cut the walk into half-metre pieces and find trunk centres in each. The
   trunk centres are landmarks. Each new sighting is matched to the nearest known trunk, and the drift is solved so
   that all sightings of a trunk agree.
3. **Fine alignment, ICP** (`register.py`): predict where every ray should hit its trunk, compare with the measured
   distance, and adjust the drift correction and the trunk shapes together until they agree best.
4. **Find trunks** (`detect.py`): group the aligned points seen from above; keep groups that are round and trunk-sized.
5. **Measure** (`fit.py`): take the slice at 1.3 m +/- 5 cm. Estimator A fits a circle. Estimator B fits a smooth
   outline and converts its area to a diameter. B is the headline when at least 240 degrees were seen, otherwise A.

**Checking the result** (`metrics.py`) is the only step that sees the truth.

`python -m experiments.check_stage2` runs one complete trial and draws `results/checks/stage2.png`.

## Design decisions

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
- **This is now the least certain number that matters:** the default heading drift is dominated by part 3, an assumed
  raw-gyro value. E4 sweeps it (`pose.gyro_bias_std_deg_s`) as well as the position drift.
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

### D11. Alignment uses landmarks, then ICP on all trunks at once
- **Decision (team, 27 Dec 2026):** coarse alignment on trunk centres first, then ICP. Passes are expected to be tens of
  centimetres to about 1 m and 1-2 degrees apart.
- **How our ICP differs from the plan's baseline:** the plan suggested Open3D point-to-plane ICP of each pass against a
  growing map. We solve all passes and all trunk shapes together instead. Opposite lanes see almost opposite sides
  of a trunk, so the two halves could slide together or apart, and a fixed map would lock in early mistakes.
- **What made it work,** found on development plots:
  - using trunks up to 6 m away, seen from ahead and behind, so that opposite lanes share some bark. DBH itself still
    uses points within 3.5 m;
  - comparing distances along each ray. Comparing noisy points with the nearest surface pulled the halves together;
  - using only zones that lie fully on the trunk. Zones hanging over the edge make it look wider;
  - letting drift change only gradually, and treating the gyro scale error as one unknown for the whole walk.
- **Assumption to remember:** a sudden jump in the phone's position, which real AR tracking can make, is not handled.
- **Side effect:** alignment also absorbs most of a range offset, because it looks like standing closer or farther.
  In a loop around one trunk, a 5 mm offset changes DBH by 1.5 mm with alignment and 8.7 mm without. E6 will show
  how much calibration still matters.

### D12. Correcting for zone width
- A zone is about 5 cm wide at 2.9 m. The bark curves away inside it, so its average distance is slightly too long and
  the trunk looks a few millimetres thin. The size of this follows from geometry, and the pipeline removes it.
- The final DBH slice also uses only zones fully on the trunk. This removed a bias of about 2 mm (4 mm on small trees)
  but lowers the arc coverage, because the edges of the view no longer count. On 8 development walks, trees with at
  least 240 degrees fell from 99% to 86%. H3 asks for 95%, so this must be watched.

### D13. Development plots and experiment plots are separate
- The pipeline was developed on plots 100 and up. Experiments use plots 0-9, so the reported results come from plots
  the pipeline was not adjusted on.

### D14. Comparing with the truth
- The phone's map as a whole may be shifted or turned. That does not affect DBH, so metrics first lay the map over the
  true tree positions, then match trees within 0.5 m.
- H4 time is calculated for a square hectare with the same lanes, including the moves between lanes.

### D15. E0 (d) in detail
- The rule "a range offset D changes DBH by -2D" holds for a fixed pose and zones facing the bark. A zone meeting the
  bark at an angle moves it by only D cos(angle). The test checks -2D x mean cosine to 0.5 mm, and -2D to 20%.

### D16. The pipeline is frozen for the experiments
- Tag `pipeline-v1` marks the measuring pipeline used in all experiments. Its settings have not changed since.
- Later commits only made the same calculations faster. Results on two test walks agree to better than a billionth of a
  metre. Any future change of settings must be listed with its reason in `results/NOTES.md`, which is copied into
  `results/SUMMARY.md`.

### D17. Zones that look slightly wrong (`layers.pointing`)
- **Decision (team, 28 Dec 2026):** each simulated sensor has a field of view up to 0.5% wider or narrower than nominal, and
  each zone points about 0.05 degrees off in a fixed random direction (both assumed). At 2.9 m that is about 2.5 mm.
- Only the simulator knows this. The pipeline keeps using the nominal directions, as the real app would.
- Calibration on the bench uses the same imperfect sensor, so its result includes the effect.
- Off by default; used in E6 and E9.

### D18. Sudden position jumps (`layers.pose_jumps`)
- **Decision (team, 28 Dec 2026):** AR tracking sometimes recognises a place and corrects itself with a jump. The simulation
  adds jumps of 5-10 cm in a random 3D direction, on average every 45 s (all assumed). A jump stays until the end.
- Off by default; used in E9.

### D19. How the experiments are run
- 10 plots, with 10 walks each in E8 and fewer in most others (see `results/NOTES.md`). A walk has its own random sensor, calibration, noise and pose errors. Walks through the same
  plot share the trees, so confidence intervals resample whole plots.
- Equal configurations are simulated once and shared, for example the default case of E4, E6 and E8.
- Switching an error layer on or off, or changing its size, leaves the random numbers of the others the same. Differences
  between configurations are then due to the change and not to luck. When the route or the number of frames changes (E3,
  E5, E7), tracking errors and noise cannot be the same; the trees, sensor and calibration still are.
- **E3** walks both sides of every row at a set distance, because in the default walk the lane centre fixes the distance.
- **E5** compares the default 5 lanes with one side only, both sides (8 passes) and a full circle of 1.5 m around each tree.
- **E6** adds known range errors twice: in a normal walk, and with a perfect pose and no alignment. Alignment can hide part of
  a range offset by shifting the path, so the second set shows the plain effect.
- **E9** uses the same plots, walks and random numbers as E8, so the two can be compared directly.
- **H2 limit:** the first setting, from easy to hard, where the share within 5% drops significantly from the default on the
  same walks, or where H1 clearly fails. "Significantly" means that the whole 95% interval of the change is below zero; the
  interval comes from resampling walks in pairs.

## Known limitations
- **Clean trunk edges (R7, deferred):** there are no distant trunks or canopy behind the trees, so trunk edges are
  often seen against empty space. Mixed edge zones are therefore cleaner than in a real forest, and results at
  trunk edges are optimistic.
- **Heading drift** of ARCore is a guess based on a raw gyro. Camera tracking would likely do better.
- **Noise mode:** the firmware runs in ultra-low-power mode, but the datasheet noise appears to be for regular mode.
- **Signal strength** does not fall with range in the simulation. A real signal does, so far zones may be rejected.
- **Zone directions are perfect by default.** A real lens has distortion. E6 and E9 test random pointing errors, but not a
  smooth distortion pattern.
- **Position jumps** from AR tracking are only simulated in E9, with assumed size and rate.
- **Same kind of model on both sides:** the alignment step describes trunks and drift much like the simulator does. E9 tests
  errors outside that description, but only those we thought of.
- Flat ground, no undergrowth and no rain or wet bark.

## Hardware test list
In order of importance. The full list of assumed values is at the end of `PARAMETERS.md`.
1. **ARCore heading drift** while walking and sweeping: `pose.gyro_bias_std_deg_s`, `pose.gyro_scale_max`.
2. ARCore position drift and jitter under canopy, including sudden jumps: `pose.drift_frac`, `pose.jitter_pos_m`,
   `pose.jump_size_m`, `pose.jump_interval_s`.
3. Range noise in ultra-low-power mode at 6 ms, compared with regular mode: `sensor.noise_short_m`, `sensor.noise_long_frac`.
4. Signal strength against range and incidence angle, to set `pipeline.min_signal`.
5. True pointing direction of each zone, for example by scanning a flat wall with marked targets:
   `sensor.fov_scale_max`, `sensor.pointing_std_deg`.
6. How the chip reports a zone that covers two surfaces: `sensor.range_rule`, `sensor.first_peak_min_weight`.
