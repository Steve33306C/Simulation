# Parameters

Generated from `configs/default.yaml` by `python -m forestsim.config`. Do not edit.

## run

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| seed | 20261228 | - | assumed | Master seed; all randomness derives from it |

## plot

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| rows | 4 | rows | assumed | Plan 4.1 |
| trees_per_row | 6 | trees | assumed | Plan 4.1 |
| spacing_m | 5.8 | m | assumed | Grid spacing, about 300 trees/ha (plan 1.2) |
| position_jitter_m | 0.2 | m | assumed | Std of planting position error, each axis |
| missing_prob | 0.03 | - | assumed | Chance that a planting position is empty |
| dbh_mean_m | 0.3 | m | assumed | Nominal DBH, truncated normal |
| dbh_sd_m | 0.06 | m | assumed | Nominal DBH spread |
| dbh_min_m | 0.2 | m | assumed | Only trees above 20 cm are measured |
| dbh_max_m | 0.45 | m | assumed | Upper nominal DBH |

## trunk

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| breast_height_m | 1.3 | m | literature:forestry DBH convention | Height where DBH is defined |
| height_m | 4.0 | m | assumed | Modelled trunk height |
| layer_step_m | 0.05 | m | assumed | Vertical mesh step; must place a layer at breast height |
| segments | 240 | - | assumed | Mesh segments around the trunk (plan asks for at least 72) |
| out_of_round_max | 0.05 | - | assumed | e drawn uniformly from 0 to this; replace with literature |
| harmonic_max | 0.01 | - | assumed | a_k for k=3..5 drawn uniformly from 0 to this |
| harmonic_orders | [3, 4, 5] | - | assumed | Plan 4.1 |
| taper_min_per_m | 0.005 | 1/m | assumed | Radius lost per metre of height |
| taper_max_per_m | 0.02 | 1/m | assumed | Radius lost per metre of height |
| lean_max_deg | 2.0 | deg | assumed | Lean drawn uniformly from 0 to this |
| bark_min_m | 0.002 | m | assumed | Bark height field, lowest to highest point |
| bark_max_m | 0.004 | m | assumed | Bark height field, lowest to highest point |
| bark_corr_m | 0.03 | m | assumed | Correlation length of bark relief around the trunk |
| bark_corr_vertical_m | 0.3 | m | assumed | Correlation length of bark relief along the trunk |

## trajectory

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| pattern | lanes | - | assumed | lanes / row_sides (both sides of each row) / one_side / loops (around each tree); E3 and E5 |
| row_distance_m | 2.9 | m | assumed | Distance from the row in patterns row_sides and one_side (E3) |
| loop_radius_m | 1.5 | m | assumed | Distance from the tree in pattern loops (E5) |
| speed_m_s | 0.4 | m/s | assumed | Walking speed (plan 4.2) |
| device_height_m | 1.3 | m | assumed | Plan 4.2 |
| lane_margin_m | 2.9 | m | assumed | Walk this far past the first and last tree |
| outer_lane_offset_m | 2.9 | m | assumed | Distance from outer lanes to their row (same as inner lanes) |
| inner_sweep_deg | 90.0 | deg | assumed | D1: swing to each side of the walking direction |
| outer_sweep_deg | 30.0 | deg | assumed | Swing about the sideways direction in the outer lanes |
| sweep_hz | 0.2 | Hz | assumed | Sweep rate |
| turn_smooth_s | 0.5 | s | assumed | Smoothing of turns at lane ends |
| bob_amp_m | 0.03 | m | assumed | Vertical gait bob |
| gait_hz | 1.8 | Hz | assumed | Step frequency |
| wobble_deg | 2.0 | deg | assumed | Roll and pitch wobble amplitude |
| frame_decimation | 3 | frames | assumed | Use every n-th frame; report with results |

## sensor

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| zones_h | 54 | zones | datasheet:Table 21 | Horizontal zones |
| zones_v | 42 | zones | datasheet:Table 21 | Vertical zones |
| fov_h_deg | 55.0 | deg | datasheet:Table 3 | Horizontal field of view |
| fov_v_deg | 42.0 | deg | datasheet:Table 3 | Vertical field of view |
| frame_rate_hz | 35.0 | Hz | repo:USB-LiDAR-VL53L9/firmware/app/lidar.h | Checked: ultra-low-power mode, 54 x 42, 6 ms exposure, about 35 fps |
| subrays | 4 | - | assumed | n x n sub-rays per zone |
| range_rule | first_peak | - | assumed | first_peak / mean / strongest_peak |
| cluster_gap_m | 0.05 | m | assumed | Depth gap that separates two surfaces inside a zone |
| first_peak_min_weight | 0.25 | - | assumed | Share of a zone needed to count as a peak or second return |
| range_min_m | 0.05 | m | datasheet:Table 22 | Precision mode |
| range_max_m | 8.0 | m | datasheet:Table 23 | Precision mode, 17% grey, outdoor cloudy. Specified at 10 ms exposure (Table 21), so optimistic at 6 ms; not critical below the 3.5 m fitting range |
| noise_short_m | 0.0012 | m | datasheet:Table 31 | Std below noise_split_m, 17% grey, cloudy, 10 ms |
| noise_long_frac | 0.002 | - | datasheet:Table 31 | Std as share of range at and beyond noise_split_m |
| noise_split_m | 2.0 | m | datasheet:Table 31 | Short/long boundary |
| exposure_ms | 6.0 | ms | repo:USB-LiDAR-VL53L9/firmware/app/lidar.h | Checked: ultra-low-power mode, 54 x 42, 6 ms exposure, about 35 fps |
| exposure_ref_ms | 10.0 | ms | datasheet:Table 31 | Exposure at which the noise was specified |
| exposure_exponent | 0.5 | - | assumed | D5: noise scales with (ref/exposure)^this |
| zone_offset_std_m | 0.0045 | m | datasheet:Table 35 | Fixed pattern at 1 m, drawn once per device |
| offset_max_m | 0.007 | m | datasheet:Table 27 | Error limit below bias_split_m; offset drawn within +/- this, then limited (R4) |
| scale_max | 0.005 | - | datasheet:Table 27 | Error limit as share of range from bias_split_m up; scale drawn within +/- this, then limited (R4) |
| bias_split_m | 1.0 | m | datasheet:Table 27 | Short/long boundary of the accuracy limit |
| bias_range_min_m | 0.5 | m | assumed | Offset and scale together obey Table 27 from here |
| bias_range_max_m | 3.5 | m | assumed | Offset and scale together obey Table 27 up to here |
| extra_offset_m | 0.0 | m | assumed | Known range offset added for the E6 sweep |
| extra_scale | 0.0 | - | assumed | Known range scale error added for the E6 sweep |
| fov_scale_max | 0.005 | - | assumed | Pointing layer: field of view wider or narrower than nominal, one value per device, uniform within +/- this |
| pointing_std_deg | 0.05 | deg | assumed | Pointing layer: std of each zone's direction error, each axis, fixed per device |
| thermal_m_per_c | 0.0001 | m/degC | datasheet:section 8.4.2 | Maximum offset drift |
| thermal_delta_c | 5.0 | degC | assumed | Temperature above calibration temperature |
| dropout_base | 0.01 | - | datasheet:section 8.2 | Range limit is defined at 99% detection |
| dropout_far_start | 0.8 | - | assumed | Dropout starts to rise at this share of range_max_m |
| grazing_deg | 75.0 | deg | assumed | Dropout starts to rise beyond this incidence angle |
| outlier_prob | 0.0075 | - | assumed | Random returns; middle of plan range 0.5-1% |

## layers

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| noise | True | - | assumed | Temporal range noise |
| fixed_pattern | True | - | assumed | Per-zone offset |
| range_bias | True | - | assumed | Global offset and scale |
| thermal | True | - | assumed | Thermal offset |
| dropouts | True | - | assumed | Missing returns |
| outliers | True | - | assumed | Random returns |
| pointing | False | - | assumed | Zones do not look exactly where the pipeline thinks; on in E9 and part of E6 |
| pose_jumps | False | - | assumed | Sudden position jumps of AR tracking; on in E9 |
| position_drift | True | - | assumed | Random position drift |
| heading_drift | True | - | assumed | Heading drift: gyro scale factor, noise and bias |
| heading_turn_random | False | - | assumed | Pessimistic extra: random error for every degree turned; needs heading_drift |
| jitter | True | - | assumed | Frame-to-frame pose noise |
| sync | True | - | assumed | Lidar-to-pose time offset |
| extrinsic | True | - | assumed | Lidar-to-phone mounting error |

## pose

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| drift_frac | 0.01 | - | assumed | D2: std of velocity error as share of walking speed, each horizontal axis |
| drift_corr_m | 10.0 | m | assumed | D2: distance over which the drift direction changes |
| gyro_scale_max | 0.005 | - | assumed | D3: gyro scale-factor error, one value per run, uniform within +/- this |
| yaw_drift_per_deg | 0.01 | deg | assumed | D3: pessimistic mode only (layers.heading_turn_random): std of random heading error per 1 deg turned |
| gyro_arw_deg_sqrt_s | 0.0028 | deg/sqrt(s) | literature:ST LSM6DSV16X rate noise density (typical) | D3: angle random walk; stands in for the phone gyro |
| gyro_bias_std_deg_s | 0.005 | deg/s | assumed | D3: leftover wandering gyro bias; ST publishes no value |
| gyro_bias_corr_s | 100.0 | s | assumed | D3: time over which the bias wanders |
| yaw_drift_deg_per_m | 0.0 | deg/m | assumed | Plan 4.4 parameter, constant-rate drift; off by default |
| jitter_pos_m | 0.002 | m | assumed | Std per axis per frame |
| jitter_rot_deg | 0.1 | deg | assumed | Std per axis per frame |
| sync_s | 0.002 | s | assumed | Pose is read this long after the lidar frame |
| extrinsic_pos_m | 0.002 | m | assumed | Size of fixed mounting offset, random direction |
| extrinsic_rot_deg | 0.3 | deg | assumed | Size of fixed mounting tilt, random axis |
| jump_size_m | [0.05, 0.1] | m | assumed | Pose jumps: smallest and largest size, random direction |
| jump_interval_s | 45.0 | s | assumed | Pose jumps: average time between jumps |

## calibration

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| enabled | True | - | assumed | Apply the bench calibration to field data |
| pipe_diameters_m | [0.11, 0.16, 0.2] | m | assumed | PVC pipe sizes (plan 4.5) |
| distances_m | [1.0, 1.5, 2.0, 3.0] | m | assumed | Sensor to pipe axis (plan 4.5) |
| pipe_length_m | 2.0 | m | assumed | Pipe stands upright, centred on the sensor |
| frames | 100 | frames | assumed | Frames recorded per pipe and distance |
| footprint_samples | 8 | - | assumed | Samples per zone side when computing the expected range |
| placement_std_m | 0.001 | m | assumed | Error in setting each bench distance |

## pipeline

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| max_fit_range_m | 3.5 | m | assumed | Ignore points beyond this range (plan section 5) |
| min_signal | 0.25 | - | assumed | Drop zones with a weaker signal; a full zone reaches this at about 75 deg incidence |
| reject_if_second_return | True | - | assumed | Drop zones where the chip reports a second surface |
| registration | True | - | assumed | Align views before fitting; switched off for comparison in E4 |
| detect_z_min_m | 1.0 | m | assumed | Height band used to find trunks (plan section 5) |
| detect_z_max_m | 1.6 | m | assumed | Height band used to find trunks (plan section 5) |
| cluster_cell_m | 0.02 | m | assumed | Grid cell used to thin points before clustering |
| cluster_eps_m | 0.06 | m | assumed | DBSCAN neighbour distance |
| cluster_min_cells | 4 | cells | assumed | DBSCAN: occupied cells needed nearby, so stray points are dropped |
| trunk_min_points | 30 | points | assumed | Smallest cluster accepted as a trunk |
| trunk_min_radius_m | 0.05 | m | assumed | Smallest radius accepted as a trunk |
| trunk_max_radius_m | 0.4 | m | assumed | Largest radius accepted as a trunk |
| trunk_max_spread_m | 0.03 | m | assumed | Largest scatter around the circle accepted as a trunk |
| piece_m | 0.5 | m | assumed | Length of walk searched for trunks at a time |
| match_gate_m | 1.5 | m | assumed | A sighting this close to a known trunk is the same trunk |
| landmark_sd_m | 0.03 | m | assumed | Expected error of a trunk centre from one short piece of walk |
| landmark_min_sightings | 2 | - | assumed | Sightings needed before a trunk is used for alignment |
| coarse_node_m | 2.0 | m | assumed | Spacing of pose corrections in the coarse step |
| fine_node_m | 0.5 | m | assumed | Spacing of pose corrections in the fine step |
| drift_prior_frac | 0.03 | - | assumed | Position drift the alignment expects, per distance walked; loose on purpose |
| drift_change_prior | 0.007 | m^-0.5 | assumed | How fast the drift may change: expected change of shift per step is this times step^1.5 |
| gyro_scale_prior | 0.01 | - | assumed | Gyro scale error the alignment expects; one unknown per walk |
| turn_prior_deg | 0.05 | deg | assumed | Heading drift the alignment expects between corrections |
| turn_prior_frac | 0.001 | - | assumed | Extra heading drift expected per amount turned |
| align_z_min_m | 0.5 | m | assumed | Trunk band used by ICP (plan section 5) |
| align_z_max_m | 2.5 | m | assumed | Trunk band used by ICP (plan section 5) |
| align_max_range_m | 6.0 | m | assumed | Alignment may use trunks this far away; DBH itself uses max_fit_range_m |
| align_sd_factor | 5.0 | - | assumed | Trust points this many times less than their noise alone suggests, because nearby points share errors |
| pointing_sd_deg | 0.1 | deg | assumed | Pointing error the alignment expects per point; lowers the weight of grazing views |
| align_max_points | 100000 | points | assumed | ICP uses about this many points |
| align_gates_m | [0.2, 0.15, 0.1, 0.08, 0.06, 0.05, 0.05, 0.05] | m | assumed | ICP: farthest point used in each iteration |
| lean_prior_deg | 3.0 | deg | assumed | Trunk lean the ICP model expects |
| taper_prior | 0.03 | 1/m | assumed | Trunk taper the ICP model expects, share of radius per metre |
| outline_harmonics | 6 | - | assumed | Detail of the smooth trunk outline |
| shape_prior_frac | 0.03 | - | assumed | Expected size of outline harmonic 2, share of radius; harmonic k expects (2/k)^2 of this |
| fit_iterations | 10 | - | assumed | Reweighting steps in the circle and outline fits |
| tukey_cut | 4.0 | - | assumed | Points beyond this many standard deviations get no weight |
| spread_floor_m | 0.0005 | m | assumed | Smallest scatter assumed when weighting points |
| footprint_min_cos | 0.3 | - | assumed | Limits the zone-width correction at grazing incidence |
| slice_min_points | 20 | points | assumed | Fewest slice points for a measurement |
| min_arc_deg | 240.0 | deg | assumed | Coverage needed to use estimator B (plan section 5) |

## metrics

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| slice_half_height_m | 0.05 | m | assumed | Slice is breast height +/- this (plan section 5) |
| arc_bin_deg | 5.0 | deg | assumed | Arc coverage is counted in bins of this width |
| arc_min_points | 3 | points | assumed | Points needed for a bin to count as covered, so stray points do not |
| match_gate_m | 0.5 | m | assumed | Measured and true tree must be this close (plan section 6) |
| map_fit_gates_m | [2.5, 1.0, 0.5] | m | assumed | Pairing distances while laying the phone map over the true one |
| h1_tolerance | 0.05 | - | assumed | H1: allowed relative DBH error |
| bootstrap_samples | 2000 | - | assumed | Resamples of plots for the 95% interval |

## cache

| Name | Value | Unit | Source | Note |
| --- | --- | --- | --- | --- |
| range_unit_m | 0.0002 | m | assumed | Storage step for cached ranges |
| threads | 6 | threads | assumed | Parallel ray-casting threads; does not affect results |
| chunk_frames | 50 | frames | assumed | Frames ray-cast at a time |

## To be replaced by measurement

Assumed physical values. The most important tests are ranked in `HOW_IT_WORKS.md`, Hardware test list.

- `plot.position_jitter_m` = 0.2 m: Std of planting position error, each axis
- `plot.missing_prob` = 0.03 -: Chance that a planting position is empty
- `plot.dbh_mean_m` = 0.3 m: Nominal DBH, truncated normal
- `plot.dbh_sd_m` = 0.06 m: Nominal DBH spread
- `plot.dbh_max_m` = 0.45 m: Upper nominal DBH
- `trunk.out_of_round_max` = 0.05 -: e drawn uniformly from 0 to this; replace with literature
- `trunk.harmonic_max` = 0.01 -: a_k for k=3..5 drawn uniformly from 0 to this
- `trunk.taper_min_per_m` = 0.005 1/m: Radius lost per metre of height
- `trunk.taper_max_per_m` = 0.02 1/m: Radius lost per metre of height
- `trunk.lean_max_deg` = 2.0 deg: Lean drawn uniformly from 0 to this
- `trunk.bark_min_m` = 0.002 m: Bark height field, lowest to highest point
- `trunk.bark_max_m` = 0.004 m: Bark height field, lowest to highest point
- `trunk.bark_corr_m` = 0.03 m: Correlation length of bark relief around the trunk
- `trunk.bark_corr_vertical_m` = 0.3 m: Correlation length of bark relief along the trunk
- `trajectory.turn_smooth_s` = 0.5 s: Smoothing of turns at lane ends
- `trajectory.bob_amp_m` = 0.03 m: Vertical gait bob
- `trajectory.gait_hz` = 1.8 Hz: Step frequency
- `trajectory.wobble_deg` = 2.0 deg: Roll and pitch wobble amplitude
- `sensor.range_rule` = first_peak -: first_peak / mean / strongest_peak
- `sensor.cluster_gap_m` = 0.05 m: Depth gap that separates two surfaces inside a zone
- `sensor.first_peak_min_weight` = 0.25 -: Share of a zone needed to count as a peak or second return
- `sensor.exposure_exponent` = 0.5 -: D5: noise scales with (ref/exposure)^this
- `sensor.fov_scale_max` = 0.005 -: Pointing layer: field of view wider or narrower than nominal, one value per device, uniform within +/- this
- `sensor.pointing_std_deg` = 0.05 deg: Pointing layer: std of each zone's direction error, each axis, fixed per device
- `sensor.thermal_delta_c` = 5.0 degC: Temperature above calibration temperature
- `sensor.dropout_far_start` = 0.8 -: Dropout starts to rise at this share of range_max_m
- `sensor.grazing_deg` = 75.0 deg: Dropout starts to rise beyond this incidence angle
- `sensor.outlier_prob` = 0.0075 -: Random returns; middle of plan range 0.5-1%
- `pose.drift_frac` = 0.01 -: D2: std of velocity error as share of walking speed, each horizontal axis
- `pose.drift_corr_m` = 10.0 m: D2: distance over which the drift direction changes
- `pose.gyro_scale_max` = 0.005 -: D3: gyro scale-factor error, one value per run, uniform within +/- this
- `pose.yaw_drift_per_deg` = 0.01 deg: D3: pessimistic mode only (layers.heading_turn_random): std of random heading error per 1 deg turned
- `pose.gyro_bias_std_deg_s` = 0.005 deg/s: D3: leftover wandering gyro bias; ST publishes no value
- `pose.gyro_bias_corr_s` = 100.0 s: D3: time over which the bias wanders
- `pose.yaw_drift_deg_per_m` = 0.0 deg/m: Plan 4.4 parameter, constant-rate drift; off by default
- `pose.jitter_pos_m` = 0.002 m: Std per axis per frame
- `pose.jitter_rot_deg` = 0.1 deg: Std per axis per frame
- `pose.sync_s` = 0.002 s: Pose is read this long after the lidar frame
- `pose.extrinsic_pos_m` = 0.002 m: Size of fixed mounting offset, random direction
- `pose.extrinsic_rot_deg` = 0.3 deg: Size of fixed mounting tilt, random axis
- `pose.jump_size_m` = [0.05, 0.1] m: Pose jumps: smallest and largest size, random direction
- `pose.jump_interval_s` = 45.0 s: Pose jumps: average time between jumps
- `calibration.placement_std_m` = 0.001 m: Error in setting each bench distance
