# Changelog

All notable changes to VineSLAM are documented in this file, following
[Keep a Changelog](https://keepachangelog.com/en/1.0.0/) format.

This file did not exist before this entry — it was seeded from `git log` by
`/gen-docs`, anchored on the existing `v1.0.0`/`v2.0.0` tags. Entries under
**[Unreleased]** cover commits since the `v2.0.0` tag; merge commits and
routine `Updated README`/`Updated gitlab-ci` commits are omitted.

## [Unreleased]

### Added
- GNSS initialisation without a heading receiver (`gnss.init_heading_from_track`, `gnss.init_track_distance`, `gnss.init_track_max_deviation`): yaw from the GNSS track over a straight stretch checked on the fixes themselves; `gnss.use_in_filter` to keep the GNSS out of the particle weights (initialisation and pose graph only), so that the filter can be evaluated against the GNSS. `scripts/benchmark/evaluate_rtk.py`: absolute error of the filter and of the pose graph against the recorded fixes. vineyard dataset B localization set-up and vineyard dataset A set-up (ROS1 bag converted to MCAP, extrinsics estimated from the data): `the vineyard dataset A set-up`, `the vineyard dataset A set-up`, `the vineyard dataset A set-up`; dataset survey in `docs/benchmark/datasets.md`.
- Ring geometry measured from the LiDAR clouds (`lidar.ring_source`, `lidar.ground_max_elevation`; default `"elevation"` = v2): ring of each point from the cloud's `ring` field or from an organized cloud (memory layout detected from the data), ring elevations measured on the first scans and image rows ordered by them; the plane segmentation uses the measured angular spacing (it had the VLP-16 values hard-coded for every LiDAR). For sensors whose rings are not uniform or not in elevation order, such as the RS-Helios 5515 of the vineyard dataset B vineyard bags (+15° … −52°, 1.3° near the horizon). On greenhouse dataset (VLP-16) unchanged. vineyard dataset B config, launch and run script (`the vineyard dataset B set-up`, `the vineyard dataset B set-up`, `the vineyard dataset B set-up`, feature extractor only so far).
- Keyframe pose graph in shadow mode (Fase 2 step F2.2; `mapping.backend: "shadow"`, default `"none"`): `PoseGraph` (GTSAM/iSAM2, optional `vineslam_backend` library built only when GTSAM is found, CMake option `VINESLAM_WITH_GTSAM`; the robots' localization build does not need it) with PF edges, gravity factors and GNSS factors (lever arm, Huber); `/vineslam/graph/markers`, `/vineslam/graph/path`, `/vineslam/graph/pf_path`; RViz "Graph" group. On greenhouse dataset (no GNSS) it reproduces the PF exactly at ~1 ms per keyframe; with the raw IMU attitude as gravity factor instead of the PF roll/pitch it drifted 30 cm in z (IMU mounting error). `the greenhouse dataset set-up` records extra topics from `VINESLAM_RECORD_EXTRA`.
- Keyframes for the pose graph (Fase 2 step F2.1; `mapping.keyframes.*`, `mapping.map_from_keyframes`, off by default): `KeyframeSelector` (every `min_distance`/`min_rotation`, only while the particle filter is unimodal) and `KeyframeStore` (pose + scan); `/vineslam/keyframes`. With only keyframe scans in the map, LeGO-LOAM-like, at 0.3 m / 5° on greenhouse dataset the map has half the points and is cleaner (wall thickness p90 8.1 → 5.0 cm) with localization unchanged (yaw RPE 0.55°/1.95° → 0.50°/2.10°); 1 m spacing made the map too sparse (planar match rate 88 % → 59 %). Enabled in `the greenhouse dataset set-up`. RViz profile: "Graph" group with the keyframes.
- Ground observation (step G1, `ground.observation`, off by default): z, roll and pitch refined against the map ground planes after every LiDAR update (`PoseRefiner` now optimises a configurable subset of the 6 DoF) and applied to every particle (`ParticleFilter::shiftParticles`). On greenhouse dataset with IMU it makes z worse on the flat start (±5 cm → −0.30 m: anchoring to the self-built map ground ratchets small biases), so the base config keeps it off; without IMU (`use_imu:=false` launch argument, new) it holds roll/pitch and z once the 2D motion model random walk is reduced: roll/pitch error p95 33°/28° → 2.9°/2.5°, z within 0.5 m (`experiments/no_imu_ground_low_noise.yaml`).
- LiDAR feature synchronisation in `vineslam_localization_node` (`lidar.sync_features`, `lidar.align_to_update_time`, `lidar.scan_time_offset`; all off by default): `FeatureScanAssembler` groups the feature topics by stamp so an update never mixes scans, each scan is mapped once (before, every arriving feature topic re-triggered the mapping, so a scan could be inserted several times, with mixed parts and at different poses), and the scan is moved from its stamp to the update time with a dead-reckoning `MotionBuffer`. On greenhouse dataset the scans were 70 ms old (median) when used; with alignment and deskew walls 2.7/8.8 → 1.6/7.9 cm (median/p90), yaw RPE p95 2.17° → 1.86°, refinement rejections in turns 72 → 6. Enabled with `lidar.deskew` in `the greenhouse dataset set-up`; `lidar_sync` counters in `/vineslam/localization/stats`.
- Gauss-Newton point-to-plane refinement (`PoseRefiner`, Fase 1 step F1.5a; diagnostics only): x/y/yaw of the dominant particle cluster refined against the map planes with the point-to-plane noise and Cauchy kernel, unobservable directions (e.g. along a corridor) left at the particle filter value, corrections gated. `refinement.mode: "diagnostics"` reports it under `refinement` in `/vineslam/localization/stats` without changing the estimate. On greenhouse dataset: 97 % accepted, 5.5 ms per update; lateral corrections 0.3 cm median, but a systematic along-track correction of ~37 ms × speed (2–3 cm), i.e. the scan is older than the predicted pose.
- Particle filter robustness (Fase 1 step F1.4): yaw noise proportional to distance travelled (`motion_model.sigma_yaw_per_m`, added in quadrature to the rotation noise) and adaptive systematic resampling (`resampling.type: "systematic"`, `resampling.ess_threshold`); code defaults keep v2 (0, `"low_variance"`). On greenhouse dataset 0.002 rad/m removes the yaw-spread collapse while driving straight (4.6 % → 0 % of updates) with walls, attitude, z and yaw RPE unchanged, and is now in `the greenhouse dataset set-up`; systematic resampling halves the resamplings with no measurable gain (experiment config only). `/vineslam/localization/stats` gains `resamples`, `ess` and `spread_yaw`.
- v3 architecture proposal (`docs/architecture/v3_proposal.md`): hybrid particle filter front-end, pose-graph back-end, future trunk landmarks.
- Ground-truth-free benchmark on the `greenhouse dataset` reference bag: run/evaluation scripts (`scripts/benchmark/`), bag config/launch, RViz profile and v2 baseline results (`the greenhouse dataset set-up`).
- IMU attitude estimator (roll/pitch from gyro + accelerometer, IMU mounting from TF, centripetal compensation) in `vineslam_localization_node`, published on `/vineslam/imu/attitude`; parameters `imu.attitude_tau` and `imu.attitude_compensate_centripetal`. Does not change the filter yet.
- First `vineslam_core` unit tests (gtest).
- Gyroscope bias estimation while stationary (`imu.gyro_bias_estimation`) and bias-corrected yaw rate in the motion model (`imu.gyro_bias_correction`), both off by default. On greenhouse dataset the UM7 bias (~0.004 rad/s in pitch rate, −3.4°/min in yaw) caused a 0.48° steady pitch error (z −0.75 m over 90 m of flat floor) and a yaw drift the filter did not correct; with both enabled: roll/pitch error median 0.27° → 0.07°, z at 90 m −0.63 → −0.18 m, yaw RPE vs LiDAR-only reference 1.12° → 0.74° median.
- Point-to-plane likelihood validated on greenhouse dataset (Fase 1 step F1.3b; still opt-in): `effective_features` 10 chosen — walls 3.9/11.2 → 2.6/7.9 cm, LiDAR update 10.9 → 3.3 ms median, attitude/z/yaw unchanged; 50 collapses the particle yaw spread. Outlier fraction and median residual at the mean pose added to the `lidar_correspondences` statistics. Corners with a LeGO-LOAM-like line test evaluated, no gain (kept off). `the greenhouse dataset set-up` now uses it (`experiments/v2_likelihood.yaml` restores v2); the code default stays `"v2"`.
- Point-to-plane LiDAR likelihood (`lidar.measurement_model: "point_to_plane"`, Fase 1 step F1.3a; default stays `"v2"`): particle weights from the shared correspondences with a Cauchy kernel (`robustCost`), per-correspondence noise from the plane thickness and tempering by an effective number of independent features; corners optional. Statistics (`used`, `tempering`, `ess`) under `lidar_correspondences` in `/vineslam/localization/stats`. First greenhouse dataset probe: LiDAR update 6.3 ms vs 13 ms (v2).
- Shared scan-to-map plane/line correspondences (`CorrespondenceBuilder`, Fase 1 step F1.2): each LiDAR feature matched once per update at the mean predicted pose and summarised by a plane (planars, ground) or line (corners) fitted to its map neighbours, with an association check against every particle's own pose; `TopologicalMap::getNodeOrientation`. Diagnostics only (`lidar.correspondences.diagnostics`, off by default; statistics under `lidar_correspondences` in `/vineslam/localization/stats`): particle weights unchanged. On greenhouse dataset: 80 % of planars matched (plane thickness 0.5 cm), 2 ms per update vs 13 ms for the v2 per-particle search.
- Copy-free neighbourhood queries on the topological map (`forEachCornerNear` / `forEachPlanarNear` / `forEachGroundPointNear`, Fase 1 step F1.1), used by the LiDAR measurement model: the query is rotated once to the node frame instead of copying and rotating every candidate. Same correspondences (`lidar.search_radius_cells: 0`), LiDAR update time halved on greenhouse dataset (median 21 → 10 ms).
- greenhouse dataset benchmark publishes a corrected LiDAR extrinsic (`base_link → velodyne` x = +0.42 m, estimated from LiDAR-only motion vs odometry; the bag's `/tf_static` is remapped away): wall thickness 5.3/13.3 → 3.8/10.6 cm (median/p90) — the map "drag" after turns came from the extrinsic. `scripts/benchmark/compare_runs.py` added.
- `vineslam_feature_extractor_node` motion compensation (`lidar.deskew`, off by default; deskew step D3): per-point times from the cloud or the azimuth, computed before invalid points are dropped; optional `imu/data` (bias-corrected gyro) and `odom` subscriptions; motion sources reported in the log and in `/vineslam/features/stats`. On greenhouse dataset it has no measurable effect (the map "drag" after turns turned out to come from the LiDAR extrinsic).
- `Deskewer` in `vineslam_core` (deskew step D2): motion compensation of LiDAR scans from optional body angular velocity (gyro or odometry yaw rate) and linear velocity (wheels), with the sensor lever arm; each source used only when recent, scan left unchanged when none is available. Not used by the nodes yet.
- Per-point time resolution for any LiDAR driver in `vineslam_core` (`point_time.h`, deskew step D1): reads the time field from the raw point buffer (auto-detected among `time`, `t`, `timestamp`, `offset_time`, …; unit and relative/absolute reference resolved), with an azimuth-based fallback for spinning LiDARs without a time field. Not used by the nodes yet.
- `motion_model.type: "2d_imu_attitude"`: roll/pitch of the particles set by the IMU attitude estimate instead of random-walking, z following slopes, z noise proportional to distance (parameters `motion_model.sigma_attitude`, `motion_model.sigma_z_per_m`). Default remains `"2d"`. On greenhouse dataset (first 300 s) roll/pitch error p95 drops from ~35° to ~1°.
- IMU gyroscope and external wheel odometry integrated as ICP initial guess in `vineslam_lidar_odometry_node`.
- `imu.offset_pitch` parameter for out-of-the-box IMU sensor usage without hardware-specific recalibration.

### Changed
- Increased the number of planar features extracted by `vineslam_feature_extractor_node`.
- Reworked the 2D motion measurement model: roll, pitch and Z noise are no longer proportional to odometry translation (previously all motion-model noise terms scaled with translation distance).
- Removed the hard-coded TF previously applied to `/odom` in `vineslam_localization_node`.
- Launch files brought up to date with current node/parameter names.

### Fixed
- Benchmark run scripts abort when the output already exists (`ros2 bag record` refused to overwrite and the analysis silently read the previous recording).
- Particle transforms composed by the `2d`/`3d` motion models accumulated float products without re-orthonormalisation (the pose was then read from a non-orthonormal rotation); the transform is now rebuilt from the pose after every increment.
- `random_seed: 0` (meant as "random") seeded the initial particle spread with the fixed seed 0; it now uses a random seed, like the motion models and resamplers already did.
- `LiDARMeasurementModel::getName()` returned `"IMUMeasurementModel"`.
- `/vineslam/mapping/stats` did not report ground points (now `ground`: processed, inserted, rejected); the never-incremented ground `updated` counter was removed.
- `vineslam_localization_node` crashed on shutdown in localization-only mode when stopped before the particle filter was initialised.
- `scripts/benchmark/compare_runs.py`: the input cache symlink pointed to itself when run prefixes were relative paths.
- Gyro yaw integration in `vineslam_localization_node` discarded every IMU interval of 0.1 s or more, so dropped IMU messages (e.g. CPU overload) silently lost real rotation; on greenhouse dataset under overload 1141 increments (132 s of rotation) were lost and the yaw diverged by 163°. Gaps up to `imu.max_gap` (0.5 s) are now integrated, with a throttled warning; same overload: final yaw error vs LiDAR-only reference 13.5°.
- Ground detector accepted descending ring pairs (signed angle test), e.g. an obstacle edge followed by the floor behind it; the ground height filter was a tautology (`abs(z) > -h/2`). The height filter now requires ground points to be more than half the configured sensor height below the sensor and stays disabled by default (`ground_height_threshold_ = 0`).
- Data race in `vineslam_localization_node`: far topological nodes were written to file and freed on a detached thread while the main thread kept reading them. Nodes are now detached from the map on the main thread and only written/freed in the background; shutdown waits for pending writes, and a node is not reloaded from a file still being written.
- Low Variance Resampling kept each particle's parent weight instead of resetting to 1/N, compounding all past likelihoods and collapsing the particle set.
- Fixed a bug in the Low Variance Resampling algorithm of the particle filter.
- Added robustness against memory leaks on topological/occupancy map structures.
- Corrected the `vineslam` metapackage (`CMakeLists.txt`/`package.xml`).

### Removed
- Removed deprecated folders no longer used by the v2.0.0 architecture.

### Docs
- Added pre-generated Doxygen documentation (`public/`, via `Doxyfile` + GitLab Pages CI).

## [2.0.0] - 2025-11-10

Major architecture rewrite: split into three co-located ROS2 packages
(`vineslam_core`, `vineslam_ros`, `vineslam` metapackage), moving from the
v1.0.0 monolithic structure to a sensor-agnostic core plus a ROS2 integration
layer, with a new modular node layout (`vineslam_feature_extractor_node`,
`vineslam_localization_node`, `vineslam_lidar_odometry_node`). See the 46
commits between `v1.0.0` and `v2.0.0` for the full detail (`git log
v1.0.0..v2.0.0`).

## [1.0.0] - 2024-11-11

Initial tagged release, predating the `vineslam_core`/`vineslam_ros` package
split.
