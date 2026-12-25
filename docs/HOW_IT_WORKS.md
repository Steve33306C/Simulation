# How ForestSim works

Plain-language explanation for the team. It will grow as each stage is built.
At the moment it holds only the design decisions, because no simulator code exists yet.

## Design decisions

Agreed with the team on 25 Dec 2026, before any code was written or any result seen.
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

### D2. Position drift is AR tracking drift, proportional to distance
- **Decision (team):** drift is what remains after ARCore/ARKit fuses camera and IMU, not raw IMU drift.
- **Model:** the error wanders smoothly and is about 1% of the distance walked: about 3 cm over the 3 m
  spent passing a tree, and up to about 35 cm over a 35 m lane. Source: assumed; swept in E4.
- What damages DBH is the relative error between frames that see the same trunk, not absolute drift.

### D3. Heading drift comes from turning, at 1%
- **Decision (team):** 0.01 degrees of heading error per 1 degree turned. Source: assumed; swept in E4.
- **Model:** the error follows the *net* rotation, so turning back cancels it. A 180 degree swing
  gives a 1.8 degree error, about 9 cm sideways at 2.9 m.
- **Why net and not total rotation:** adding up every swing regardless of direction would give about
  60 degrees of error in one 35 m lane with the D1 sweep, which is not a usable model of AR tracking.
- The plan's `yaw_drift_deg_per_m` stays available as a setting, with default 0.

### D4. Smooth first, then wrap a string around the trunk
- **Decision (team):** the algorithm smooths the noisy surface points before working out girth,
  then measures girth like a string wrapped around the bark.
- **In the pipeline (estimator B):** fit a smooth closed curve through the points, take its outer
  envelope (convex hull), then DBH = perimeter / pi. Smoothing must come first: a string around raw noisy
  points would rest on the outliers and read too large.
- **In the ground truth:** girth is also the outer envelope of the true bark at 1.3 m, because a real
  tape bridges the grooves. DBH is still girth / pi. Tracing every bump instead would make the "true" DBH
  depend on mesh detail (0.3 to 19 mm extra for 4 mm bark on a 30 cm trunk in a quick check).

### D5. Sensor noise adjusted for exposure time
- **Decision (team):** the datasheet's 1.2 mm noise (Table 31, outdoor cloudy, below 2 m) was measured at
  10 ms exposure, but the device uses 6 ms. Scale by sqrt(10/6) to about 1.55 mm. The same factor applies
  to the 0.2% figure at 2 m and beyond. Source: datasheet value with an assumed scaling.
