# VineSLAM - ROS2 Interfaces

## Architecture Overview

VineSLAM v2.0.0 features a modular architecture with three main nodes:

- **`vineslam_feature_extractor_node`**: Processes raw LiDAR data and extracts features
- **`vineslam_lidar_odometry_node`**: ICP-based scan-to-scan LiDAR odometry, providing frame-to-frame motion estimates from extracted features (standalone, does not require the localization node)
- **`vineslam_localization_node`**: Performs particle filter localization using multi-sensor fusion

---

## ROS2 Nodes

### `vineslam_feature_extractor_node`

Processes raw LiDAR point clouds and extracts geometric features.

#### Subscribed Topics
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/lidar_points` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Raw LiDAR point cloud |
| `imu/data` | [sensor_msgs/Imu](https://docs.ros2.org/humble/api/sensor_msgs/msg/Imu.html) | Only with `lidar.deskew`: angular velocity for motion compensation (rotated to `base_frame_id` with the IMU TF, gyro bias learned while the odometry reports the robot stopped). Optional |
| `odom` | [nav_msgs/Odometry](https://docs.ros2.org/humble/api/nav_msgs/msg/Odometry.html) | Only with `lidar.deskew`: linear velocity, and yaw rate when there is no recent IMU. Optional |

#### Published Topics
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/vineslam/features/corners` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Sharp corner features |
| `/vineslam/features/planars` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Flat planar features |
| `/vineslam/features/planars_less_flat` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Less flat planar features |
| `/vineslam/features/corners_less_sharp` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Only with `features.lego_sets`: LeGO-LOAM less-sharp edges (base frame) |
| `/vineslam/features/outliers` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Only with `features.lego_sets`: LeGO-LOAM outlier cloud (x, y, z; base frame) |
| `/vineslam/features/less_flat_lego` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Only with `features.lego_sets`: LeGO-LOAM less flat, ground included (base frame) |
| `/vineslam/features/ground_plane` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Ground plane points |
| `/vineslam/features/stats` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | Feature extraction statistics (JSON); `deskew` reports the motion sources and point-time source used for the scan, or `disabled` |

#### Transform Frames
- **Listens**: `base_link` → `lidar_frame_id`; with `lidar.deskew` also `base_link` → IMU message `frame_id` (the IMU is skipped with a warning if missing)

#### Parameters
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `lidar_type` | string | `"Velodyne"` | LiDAR sensor type. Supported (`"Velodyne`, `"Robosense"`, `"Ouster"`) |
| `random_seed` | int | `0` | Seed of the RANSAC plane fits (`std::srand`); `0` leaves the generator unseeded, as before. Set it (with the localization's) for reproducible replays (`scripts/benchmark/golden_replay.sh`) |
| `world_frame_id` | string | `"map"` | World/map frame ID |
| `base_frame_id` | string | `"base_link"` | Robot base frame ID |
| `lidar_frame_id` | string | `"lidar"` | LiDAR sensor frame ID |
| `robot_dimensions.x` | double | `1.0` | Robot dimension in x (meters) |
| `robot_dimensions.y` | double | `1.0` | Robot dimension in y (meters) |
| `robot_dimensions.z` | double | `1.0` | Robot dimension in z (meters) |
| `features.lego_sets` | bool | `false` | Feature extractor (v3 S4): also extract and publish LeGO-LOAM's sets on `vineslam/features/corners_less_sharp` (20 edges per sub-region, including the corners), `vineslam/features/outliers` (points of the rejected segments above the ground rows, every 5th column) and `vineslam/features/less_flat_lego` (less flat with the ground, LeGO-LOAM ground mask: every pair of ground rows within 10°). The less-sharp edges are marked as corners, so the planars change slightly; `planars_less_flat` then leaves the ground-mask points out |
| `lidar.ring_source` | string | `"elevation"` | Ring (image row) of each point: `"elevation"` (v2: from the point elevation with the fixed per-`lidar_type` parameters), `"field"` (the cloud's `ring` field), `"organized"` (organized cloud; the memory layout, ring-fastest or ring-slowest, is detected from the first cloud) or `"auto"` (field, else organized, else elevation). With field/organized the ring elevations are measured on the first 5 scans, rows are ordered by them and the ground candidate rows and vertical spacing come from them (logged at start-up); unavailable sources fall back to elevation with an error |
| `lidar.ground_max_elevation` | double | `-2.0` | With a measured ring geometry: rings below this elevation are ground candidates [deg] (−2° reproduces the 7 ground rings of the VLP-16) |
| `lidar.deskew` | bool | `false` | Compensate the robot motion during each scan. Uses whatever is available and recent (bias-corrected gyro, odometry yaw rate without IMU, odometry linear velocity); with none the scan is used as received and a throttled warning is logged |
| `lidar.point_time_field` | string | `"auto"` | Per-point time field: a field name, `"auto"` (tries `time`, `t`, `timestamp`, `time_stamp`, `offset_time`, `time_offset`), or `"azimuth"` to estimate times from the azimuth (spinning LiDARs) |
| `lidar.point_time_unit` | string | `"auto"` | `"auto"` (float field: s, integer field: ns), `"s"`, `"ms"`, `"us"`, `"ns"` |
| `lidar.point_time_reference` | string | `"auto"` | `"auto"` (absolute if epoch-like), `"relative"` (offset from the cloud stamp), `"absolute"` |
| `lidar.scan_period` | double | `0.1` | Revolution period [s], azimuth estimate only |
| `lidar.rotation_direction` | string | `"cw"` | Spin direction seen from above (`"cw"`, `"ccw"`), azimuth estimate only (Velodyne: `"cw"`) |
| `lidar.stamp_at_scan_end` | bool | `true` | Whether the cloud stamp is the end (true) or start of the scan, azimuth estimate only |

---

### `vineslam_lidar_odometry_node`

ICP-based scan-to-scan LiDAR odometry (node name: `vineslam_lidar_odometry_icp`). Estimates frame-to-frame motion from corner/planar features, with optional external odometry and IMU gyroscope integration as an initial guess for ICP, and an optional 2D-constrained mode. Runs independently of `vineslam_localization_node` — see `launch/run_lidar_odometry.launch.py`.

#### Subscribed Topics
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `vineslam/features/corners` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Corner features (from `vineslam_feature_extractor_node`) |
| `vineslam/features/ground_plane` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Ground plane / planar features used as the "planars" input for ICP |
| `/odom` | [nav_msgs/Odometry](https://docs.ros2.org/humble/api/nav_msgs/msg/Odometry.html) | External wheel odometry, used as ICP initial guess when `use_external_odom` is enabled |
| `/imu/data` | [sensor_msgs/Imu](https://docs.ros2.org/humble/api/sensor_msgs/msg/Imu.html) | IMU gyroscope data, used as ICP initial guess when `use_imu` is enabled |

#### Published Topics
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `vineslam/lidar_odom` | [nav_msgs/Odometry](https://docs.ros2.org/humble/api/nav_msgs/msg/Odometry.html) | Estimated LiDAR odometry (pose + twist) |
| `vineslam/lidar_odom/pose` | [geometry_msgs/PoseStamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseStamped.html) | Estimated pose only |
| `vineslam/lidar_odom/stats` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | ICP odometry statistics (JSON) |

#### Transform Frames
- **Broadcasts** (when `publish_tf` is `true`): `lidar_odom_frame_id` → `base_frame_id`

#### Parameters
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `lidar_odom_frame_id` | string | `""` | Odometry frame ID broadcast in TF — must be set explicitly (no in-code default) |
| `base_frame_id` | string | `""` | Robot base frame ID — must be set explicitly (no in-code default) |
| `lidar_frame_id` | string | `""` | LiDAR sensor frame ID — must be set explicitly (no in-code default) |
| `publish_tf` | bool | *(uninitialized)* | Whether to broadcast the `lidar_odom_frame_id` → `base_frame_id` transform — declared without an in-code default; always set explicitly in launch files |
| `max_icp_iterations` | int | `100` | Maximum iterations for ICP |
| `icp_tolerance` | double | `0.001` | ICP convergence tolerance |
| `icp_distance_threshold` | double | `0.5` | Maximum correspondence distance for ICP (meters) |
| `reject_outliers` | bool | `true` | Enable outlier rejection in ICP |
| `use_corners` | bool | `true` | Use corner features in ICP |
| `use_planars` | bool | `true` | Use planar features in ICP |
| `map_resolution` | double | `0.2` | Grid resolution for the internal feature occupancy map (meters) |
| `map_max_range` | double | `50.0` | Maximum range for features stored in the internal map (meters) |
| `use_constant_velocity` | bool | `false` | Enable constant-velocity motion prediction between scans |
| `use_external_odom` | bool | `false` | Use external wheel odometry (`/odom`) as ICP initial guess |
| `use_imu` | bool | `false` | Use IMU gyroscope (`/imu/data`) as ICP initial guess |
| `external_odom_timeout` | double | `0.2` | Timeout for external odometry data (seconds) |
| `imu_timeout` | double | `0.1` | Timeout for IMU data (seconds) |
| `enable_2d_mode` | bool | `false` | Constrain odometry estimation to 2D (x, y, yaw only) |
| `enable_differential_drive` | bool | `false` | Constrain odometry to differential-drive kinematics (no lateral motion) |

---

### `vineslam_localization_node`

Multi-sensor particle filter localization with topological mapping.

#### Subscribed Topics
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/vineslam/features/corners` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Corner features from extractor |
| `/vineslam/features/planars` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Planar features from extractor |
| `/vineslam/features/planars_less_flat` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Less flat features from extractor |
| `/vineslam/features/ground_plane` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Ground plane from extractor |
| `/imu/data` | [sensor_msgs/Imu](https://docs.ros2.org/humble/api/sensor_msgs/msg/Imu.html) | IMU data (angular velocity, orientation) |
| `/gps/fix` | [sensor_msgs/NavSatFix](https://docs.ros2.org/humble/api/sensor_msgs/msg/NavSatFix.html) | GPS position (lat/lon/alt) |
| `/gps/heading` | [geometry_msgs/Vector3Stamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/Vector3Stamped.html) | GPS heading vector |
| `/odom` | [nav_msgs/Odometry](https://docs.ros2.org/humble/api/nav_msgs/msg/Odometry.html) | Wheel odometry |

#### Published Topics

**Localization Outputs:**
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/vineslam/localization/pose` | [geometry_msgs/PoseWithCovarianceStamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseWithCovarianceStamped.html) | Estimated robot pose with covariance |
| `/vineslam/localization/particles` | [geometry_msgs/PoseArray](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseArray.html) | Particle filter particle cloud |
| `/vineslam/localization/stats` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | Particle filter statistics (JSON) |
| `/vineslam/localization/current_state` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | Current localization state |
| `/vineslam/localization/correspondences` | [visualization_msgs/MarkerArray](https://docs.ros2.org/humble/api/visualization_msgs/msg/MarkerArray.html) | Feature correspondences visualization |
| `/vineslam/keyframes` | [geometry_msgs/PoseArray](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseArray.html) | Only with `mapping.keyframes.enabled`: poses of all keyframes, republished when one is created (transient local) |
| `/vineslam/scan_to_map/pose` | [geometry_msgs/PoseStamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseStamped.html) | Only with `scan_to_map.mode` `diagnostics`: pose optimised by the LeGO-LOAM scan-to-map step from the dominant particle cluster (not used by the filter) |
| `/vineslam/scan_to_map/map` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Only with `scan_to_map.publish_map`: the optimiser's local map (transient local) |
| `/vineslam/scan_to_map/map_global` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Only with `scan_to_map.publish_map`: the whole map of the keyframe clouds at their current (pose graph) poses, voxel 0.4 m, republished after every loop closure and every 30 keyframes (node files read one at a time; transient local) |
| `/vineslam/graph/markers` | [visualization_msgs/MarkerArray](https://docs.ros2.org/humble/api/visualization_msgs/msg/MarkerArray.html) | Only with `mapping.backend` `shadow` or `pose_graph`: graph nodes (coloured by the correction to the PF pose), PF edges, corrections, GNSS fixes, links and 2σ discs, loop closures (`loops` green, latest rejected attempts `loops_rejected` red) (transient local) |
| `/vineslam/graph/path` | [nav_msgs/Path](https://docs.ros2.org/humble/api/nav_msgs/msg/Path.html) | Only with `mapping.backend` `shadow` or `pose_graph`: optimised keyframe poses (transient local) |
| `/vineslam/graph/pf_path` | [nav_msgs/Path](https://docs.ros2.org/humble/api/nav_msgs/msg/Path.html) | Only with `mapping.backend` `shadow` or `pose_graph`: PF keyframe poses (transient local) |

**Mapping Outputs:**
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/vineslam/mapping/corners` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Global corner feature map |
| `/vineslam/mapping/planars` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Global planar feature map |
| `/vineslam/mapping/ground` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Global ground plane map |
| `/vineslam/mapping/topological` | [visualization_msgs/MarkerArray](https://docs.ros2.org/humble/api/visualization_msgs/msg/MarkerArray.html) | Topological map visualization |
| `/vineslam/mapping/stats` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | Mapping statistics (published every 5s): JSON with `corners`/`planars` (processed, inserted, updated, rejected), `ground` (processed, inserted, rejected) and `map_queries` (total, failed) |

**Debug Outputs:**
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/vineslam/input/gps` | [geometry_msgs/PoseStamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseStamped.html) | GPS measurements in map frame |
| `/vineslam/input/odom` | [nav_msgs/Odometry](https://docs.ros2.org/humble/api/nav_msgs/msg/Odometry.html) | Processed odometry data |
| `/vineslam/imu/attitude` | [geometry_msgs/Vector3Stamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/Vector3Stamped.html) | IMU attitude in `base_frame_id` from the gyro + accelerometer complementary filter: `x` = roll, `y` = pitch [rad, REP-103], `z` unused. Published for every IMU message once the IMU → base TF is available |

#### Transform Frames
- **Broadcasts**: `base_frame_id` → `world_frame_id` (map)
- **Listens**: `odom` → `base_frame_id`, `base_frame_id` → `imu_frame_id`, `base_frame_id` → `gps_frame_id`
- **Requires** `base_frame_id` → IMU message `frame_id` (static) for attitude estimation; without it the attitude estimator stays disabled and a throttled warning is logged

---

## Parameters Reference

### Frame Configuration
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `world_frame_id` | string | `""` | Map/world reference frame — must be set explicitly (no in-code default for this node) |
| `base_frame_id` | string | `""` | Robot base reference frame — must be set explicitly (no in-code default for this node) |
| `imu_frame_id` | string | `""` | IMU sensor frame — must be set explicitly (no in-code default for this node) |
| `gps_frame_id` | string | `""` | GPS sensor frame — must be set explicitly (no in-code default for this node) |

### Particle Filter
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `num_particles` | int | `100` | Number of particles |
| `random_seed` | int | `0` | Seed of every random generator of the particle filter (initialisation, motion models, resampling; each gets `random_seed + k`); `0` = a random seed per run (non-deterministic, as before). With a fixed seed a replay of the same input gives the same output (`scripts/benchmark/golden_replay.sh`) |
| `min_translation_update` | double | `0.1` | Minimum translation to trigger a filter update (m) |
| `min_rotation_update` | double | `0.05` | Minimum rotation to trigger a filter update (rad) |
| `resampling.type` | string | `"low_variance"` | `"low_variance"` (v2: resample after every update) or `"systematic"` (resample only when the ESS drops below `resampling.ess_threshold`, weights accumulate in between); unknown values fall back to `"low_variance"` with an error |
| `resampling.ess_threshold` | double | `0.5` | `systematic` only: ESS fraction of the number of particles below which the set is resampled |
| `scan_to_map.mode` | string | `"off"` | v3 S1, requires `mapping.keyframes.enabled`: `"off"` (v2), `"diagnostics"` or `"apply"` (v3 S3: the particles are then moved rigidly, spread preserved, to the optimised pose before the mapping and the keyframes; counters `applied` / `rejected`). after every LiDAR update, the LeGO-LOAM scan-to-map optimisation (`ScanToMapOptimizer`: 6 DoF, 5-NN point-to-line / point-to-plane, Gauss-Newton) of the scan corners and planars + ground against the latest keyframes, from the dominant particle cluster; reported under `scan_to_map` in `/vineslam/localization/stats` and on `/vineslam/scan_to_map/pose`, the estimate is unchanged |
| `scan_to_map.gain` | double | `1.0` | `"apply"`: fraction of the correction applied (1 = LeGO-LOAM: the estimate is the optimised pose) |
| `scan_to_map.max_correction_xy` | double | `0.5` | `"apply"`: larger x/y corrections are rejected [m] |
| `scan_to_map.max_correction_angle` | double | `0.0524` | `"apply"`: larger roll, pitch or yaw corrections are rejected [rad] |
| `scan_to_map.publish_map` | bool | `false` | Publish the optimiser's local map on `/vineslam/scan_to_map/map` (at most every 2 s, when rebuilt) and the whole keyframe map at the current poses on `/vineslam/scan_to_map/map_global` (after loop closures and every 30 keyframes; `global_map_ms` in the stats) |
| `scan_to_map.local_map` | string | `"recent"` | v3 S5: local map of the optimiser: `"recent"` (the latest `scan_to_map.keyframes`, LeGO-LOAM with loop closure) or `"radius"` (keyframes within `scan_to_map.local_radius`, one per `scan_to_map.keyframe_voxel` of their positions, LeGO-LOAM without loop closure) |
| `scan_to_map.local_radius` | double | `40.0` | `"radius"`: [m]; below the 50 m within which the topological nodes (and their keyframe scans) are resident |
| `scan_to_map.keyframe_voxel` | double | `1.0` | `"radius"`: voxel of the keyframe positions, the latest keyframe of each is used [m] |
| `scan_to_map.port_compat` | bool | `true` | Reproduce the LeGO-LOAM-SR port used as the benchmark reference (corner line direction, degeneracy test); `false`: original LeGO-LOAM |
| `scan_to_map.keyframes` | int | `50` | Latest keyframes in the local map of the optimisation |
| `scan_to_map.features` | string | `"vineslam"` | Scan features of the optimisation and its keyframes: `"vineslam"` (corners, planars + ground of the filter) or `"lego"` (v3 S4: LeGO-LOAM's less-sharp edges, less flat with ground and outliers, from the extractor with `features.lego_sets`; requires `lidar.sync_features`) |
| `refinement.mode` | string | `"off"` | Gauss-Newton x/y/yaw point-to-plane refinement of the dominant particle cluster after every LiDAR update (Fase 1 F1.5): `"off"` (v2) or `"diagnostics"` (run and reported under `refinement` in `/vineslam/localization/stats`; pose and map unchanged); unknown values fall back to `"off"` with an error. Noise, kernel and tempering from `lidar.point_to_plane.*`, neighbourhoods from `lidar.correspondences.*` |
| `refinement.iterations` | int | `3` | Gauss-Newton iterations (planes re-associated at each one) |
| `refinement.max_correction_xy` | double | `0.15` | Larger x/y corrections are rejected [m] |
| `refinement.max_correction_yaw` | double | `0.0262` | Larger yaw corrections are rejected [rad] |
| `refinement.degeneracy_max_std` | double | `0.15` | Directions whose tempered std dev exceeds this are not corrected (left at the particle filter value) [m, yaw scaled by 10 m] |
| `ground.observation` | string | `"off"` | Ground observation (step G1) after every LiDAR update: z, roll and pitch of the estimate refined against the map ground planes (Gauss-Newton, Cauchy kernel; noise from `lidar.point_to_plane.*`) and every particle shifted by `ground.gain` times the correction. `"off"` (v2), `"z"` (z only; roll/pitch stay with the IMU and the ground roll/pitch are only reported) or `"z_roll_pitch"` (for robots without IMU). Statistics under `ground` in `/vineslam/localization/stats`; unknown values fall back to `"off"` with an error |
| `ground.gain` | double | `0.3` | Fraction of the observed correction applied per update (0–1) |
| `ground.iterations` | int | `3` | Gauss-Newton iterations (planes re-associated at each one) |
| `ground.min_correspondences` | int | `30` | Fewer ground planes: no correction |
| `ground.max_correction_z` | double | `0.3` | Larger z corrections are rejected [m] |
| `ground.max_correction_tilt` | double | `0.0524` | Larger roll or pitch corrections are rejected [rad] |
| `ground.max_normal_angle` | double | `0.349` | Only map planes whose normal is within this angle of the vertical are used [rad] |

### Motion Model (2D)
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `motion_model.sigma_xx` | double | `0.02` | Noise in X per unit translation distance |
| `motion_model.sigma_yy` | double | `0.02` | Noise in Y per unit translation distance |
| `motion_model.sigma_xy` | double | `0.01` | Additional Y noise per unit rotation (drift during turns) |
| `motion_model.sigma_yaw_yaw` | double | `0.02` | Rotation noise per unit rotation |
| `motion_model.sigma_yaw_trans` | double | `0.01` | Additional x/y noise per unit rotation [m/rad] (despite the name, it does not act on yaw) |
| `motion_model.sigma_zz` | double | `0.01` | Fixed Z noise, not proportional to translation (for rough terrain) |
| `motion_model.sigma_roll` | double | `0.005` | Roll noise per unit translation |
| `motion_model.sigma_pitch` | double | `0.005` | Pitch noise per unit translation |
| `motion_model.type` | string | `"2d"` | Motion model: `"2d"` (v2 behaviour) or `"2d_imu_attitude"` (roll/pitch of every particle set to the IMU attitude estimate plus `sigma_attitude` noise instead of random-walking; z follows the slope; requires the IMU → base TF) |
| `motion_model.sigma_attitude` | double | `0.01` | `2d_imu_attitude` only: std dev of roll/pitch around the IMU attitude [rad] |
| `motion_model.sigma_z_per_m` | double | `0.02` | `2d_imu_attitude` only: std dev of z noise per meter travelled [m/m] |
| `motion_model.sigma_yaw_per_m` | double | `0.0` | Yaw noise per meter travelled [rad/m], added in quadrature to the rotation noise: keeps the particle yaw spread from collapsing when driving straight (`0` = v2 behaviour) |

### GNSS Configuration
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `gnss.datum_latitude` | double | `0.0` | Datum (origin) of the SLAM system — latitude (decimal degrees) |
| `gnss.datum_longitude` | double | `0.0` | Datum (origin) of the SLAM system — longitude (decimal degrees) |
| `gnss.datum_altitude` | double | `0.0` | Datum (origin) of the SLAM system — altitude (meters) |
| `gnss.heading_offset` | double | `0.0` | GPS heading offset due to antenna mounting scheme (degrees) |
| `gnss.use_gnss` | bool | `true` | Enable GPS position measurements |
| `gnss.use_heading` | bool | `true` | Enable GPS heading measurements |
| `gnss.use_in_filter` | bool | `true` | GNSS measurement model in the particle weights; `false`: the GNSS only initialises the filter (and feeds the pose graph) |
| `gnss.init_heading_from_track` | bool | `false` | Initial yaw from the GNSS track over a straight stretch instead of the heading topic (for receivers without a usable heading). Straightness from the fixes, forward/reversing from the odometry translation |
| `gnss.init_track_distance` | double | `3.0` | Length of the straight stretch for the track heading [m] |
| `gnss.init_track_max_deviation` | double | `0.1` | Maximum distance of the stretch's fixes to its chord [m]; otherwise a new stretch starts |

### IMU Configuration
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `imu.use_gyro` | bool | `true` | Enable gyroscope constraint in the motion model |
| `imu.use_imu` | bool | `true` | Enable IMU orientation (pitch) measurements |
| `imu.offset_pitch` | double | `0.0` | Static offset applied to the pitch component of the IMU observation |
| `imu.attitude_tau` | double | `1.5` | Time constant [s] of the accelerometer correction in the attitude estimator (larger = trust the gyro longer) |
| `imu.attitude_compensate_centripetal` | bool | `true` | Remove the odometry centripetal acceleration (v · ω, lateral) from the accelerometer before the attitude correction |
| `imu.max_gap` | double | `0.5` | Largest gap between IMU messages [s] whose rotation is still integrated into the motion-model yaw (dropped messages); larger gaps are skipped with a throttled warning |
| `imu.gyro_bias_estimation` | bool | `false` | Learn the gyroscope bias while the wheel odometry reports the robot stopped (\|v\|, \|ω\| < 0.01) and remove it in the attitude estimator. Without it a bias b causes a steady roll/pitch error ≈ b · `imu.attitude_tau` |
| `imu.gyro_bias_correction` | bool | `false` | Use the yaw rate rotated to `base_frame_id` with the IMU TF and with the learned bias removed in the motion model, instead of the raw (NED→ENU swapped) gyro z. Requires `imu.gyro_bias_estimation` |

### LiDAR Configuration
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `lidar.use_lidar` | bool | `true` | Enable LiDAR feature measurements |
| `lidar.use_gpu` | bool | `false` | Enable GPU (CUDA) acceleration for the LiDAR measurement model |
| `lidar.sync_features` | bool | `false` | Use only complete scans (corners, planars and ground with the same stamp), each in one update and mapped once with the pose of that update; `false` keeps the latest message of each feature topic (v2). Counters under `lidar_sync` in `/vineslam/localization/stats` |
| `lidar.align_to_update_time` | bool | `false` | Requires `lidar.sync_features`: move each scan from its stamp to the robot frame at the update (odometry) time with the dead-reckoning motion in between (odometry, gyro yaw; roll/pitch/z changes neglected). Scans newer than the odometry wait for the next update; scans outside the 2 s history are used as they are, with a warning |
| `lidar.scan_time_offset` | double | `0.0` | Added to the scan stamp for the alignment [s] (e.g. the mean point time relative to the stamp without deskew) |
| `lidar.planar_source` | string | `"flat"` | Planar features of the filter, the refinement, the map and the keyframes: `"flat"` (the extractor's flat planars, v2) or `"less_flat"` (the less-flat planars after a voxel filter, LeGO-LOAM-like: features at all ranges instead of mostly within 3 m). Counts under `planars` in `/vineslam/localization/stats` |
| `lidar.planar_voxel_size` | double | `0.2` | `"less_flat"`: voxel edge; one planar per voxel, the measured point closest to the voxel centroid [m] |
| `lidar.planar_max_points` | int | `0` | `"less_flat"`: cap on the planars per scan after the voxel filter, uniform subsampling (`0` = no cap) |
| `lidar.search_radius_cells` | int | `0` | Map cells searched around each feature for its correspondence: `0` = only its own cell (v2 behaviour), `1` = 3×3×3 neighbourhood. `1` is ~7× slower with the current nearest-neighbour model and does not run in real time on greenhouse dataset |
| `lidar.measurement_model` | string | `"v2"` | LiDAR likelihood: `"v2"` (per-particle nearest map point, sum of Gaussians) or `"point_to_plane"` (Fase 1 F1.3: shared plane correspondences, Cauchy kernel, tempered). Unknown values fall back to `"v2"` with an error |
| `lidar.point_to_plane.sigma` | double | `0.03` | Feature position noise [m]; each correspondence uses sqrt(sigma² + plane thickness²) |
| `lidar.point_to_plane.kernel_scale` | double | `3.0` | Cauchy kernel scale in units of that sigma (quadratic below, logarithmic above) |
| `lidar.point_to_plane.effective_features` | double | `50.0` | Tempering: the matched features count as this many independent measurements (lower = flatter weights, higher ESS) |
| `lidar.point_to_plane.use_corners` | bool | `false` | Include corners as point-to-line correspondences |
| `lidar.correspondences.diagnostics` | bool | `false` | Fase 1 F1.2: build plane/line correspondences once per update at the mean predicted pose and publish their statistics under `lidar_correspondences` in `/vineslam/localization/stats` (per feature kind, also `by_range`: queried / matched / few_neighbours / too_thick per range band 0–3, 3–5, 5–10, 10–20, >20 m). Diagnostics only, particle weights unchanged |
| `lidar.correspondences.k_neighbours` | int | `5` | Map neighbours used to fit each plane/line |
| `lidar.correspondences.min_neighbours` | int | `3` | Fewer neighbours within `max_neighbour_dist`: no correspondence |
| `lidar.correspondences.search_radius_cells` | int | `1` | Map cells searched around each feature (as `lidar.search_radius_cells`) |
| `lidar.correspondences.max_neighbour_dist` | double | `0.5` | Neighbours farther than this from the feature are ignored [m] |
| `lidar.correspondences.min_extent` | double | `0.02` | Minimum spread (std dev) of the neighbours within the plane / along the line [m] |
| `lidar.correspondences.max_plane_thickness` | double | `0.05` | Maximum RMS distance of the neighbours to their plane [m] |
| `lidar.correspondences.max_line_thickness` | double | `0.05` | Maximum RMS distance of the neighbours to their line [m] |
| `lidar.correspondences.max_thickness_ratio` | double | `0.5` | Maximum thickness / spread of the neighbours (rejects compact non-planar clusters such as vegetation) |
| `lidar.correspondences.association_check_samples` | int | `0` | Correspondences per update re-matched with every particle's own pose to measure association agreement (`0` = off; costs ~4 ms per update with 20 on greenhouse dataset) |

### Localization
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `localization.initialization_type` | int | `0` | Initialization: `0` → interactive marker initialization, `1` → initialization with last pose estimated during last execution, `2` → initialization with fixed pose stored in a file |

### Mapping
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `mapping.enable_mapping` | bool | `false` | Enable **map building**, or perform **Localization-only** with a previously built map |
| `mapping.keyframes.enabled` | bool | `false` | Create and store keyframes (pose + scan) after LiDAR updates, published on `/vineslam/keyframes`; `keyframes` object in `/vineslam/localization/stats` (Fase 2 F2.1). Keyframe scans are kept with the topological node containing their pose (v3 S5): written to `keyframes_<node>.bin` and freed when the node is released (50 m), read back when the robot returns; at shutdown the LeGO-LOAM-like map of every keyframe at its final pose is exported to `output_map/map_keyframes_lego.ply` (with `scan_to_map`). `resident_scans`, `nodes`, `nodes_on_file` under `keyframes` and `rss_mb` in `/vineslam/localization/stats` |
| `mapping.keyframes.min_distance` | double | `1.0` | Translation since the last keyframe that creates a new one [m] |
| `mapping.keyframes.min_rotation` | double | `0.1745` | Yaw change since the last keyframe that creates a new one [rad] |
| `mapping.keyframes.min_cluster_mass` | double | `0.9` | Keyframes only while the particle filter is unimodal (dominant cluster weight fraction); otherwise postponed |
| `mapping.map_from_keyframes` | bool | `false` | Requires `mapping.keyframes.enabled`: only keyframe scans are inserted into the map (LeGO-LOAM-like; the map becomes a function of the keyframes). `false`: every scan (v2) |
| `mapping.backend` | string | `"none"` | Keyframe pose graph (Fase 2 F2.2; requires `mapping.keyframes.enabled` and a build with GTSAM, see `VINESLAM_WITH_GTSAM`): `"none"` (v2) or `"shadow"` (iSAM2 graph with PF edges, gravity factors from the PF roll/pitch at each keyframe and GNSS factors; optimised and published on `/vineslam/graph/*`, nothing fed back); or `"pose_graph"` (Fase 2 F2.3a: as `"shadow"`, and at every keyframe the particles are moved rigidly by the graph correction, capped by `max_correction_xy`/`max_correction_yaw`). `graph` object in `/vineslam/localization/stats` |
| `mapping.backend.edge_sigma_xy` / `edge_sigma_xy_per_m` | double | `0.02` / `0.01` | PF edge noise in x/y: base [m] + per metre between the keyframes [m/m] |
| `mapping.backend.edge_sigma_z` / `edge_sigma_z_per_m` | double | `0.02` / `0.01` | PF edge noise in z [m], [m/m] |
| `mapping.backend.edge_sigma_tilt` / `edge_sigma_tilt_per_m` | double | `0.0035` / `0.0035` | PF edge noise in roll/pitch [rad], [rad/m] |
| `mapping.backend.edge_sigma_yaw` / `edge_sigma_yaw_per_m` | double | `0.0017` / `0.0035` | PF edge noise in yaw [rad], [rad/m] |
| `mapping.backend.attitude_sigma` | double | `0.0087` | Gravity (attitude) factor noise [rad] |
| `mapping.backend.gnss_sigma_xy` | double | `0.05` | GNSS factor horizontal sigma when the fix has no covariance [m] |
| `mapping.backend.gnss_sigma_z` | double | `0.1` | GNSS factor vertical sigma [m] (set it large when the receiver gives no altitude) |
| `mapping.backend.gnss_sigma_xy_min` | double | `0.0` | Floor of the horizontal sigma of the GNSS factors [m] (consecutive fixes have correlated errors) |
| `mapping.backend.max_correction_xy` | double | `0.2` | `"pose_graph"`: maximum x/y correction applied per keyframe; the rest follows at the next keyframes [m] |
| `mapping.backend.max_correction_yaw` | double | `0.0175` | `"pose_graph"`: maximum yaw correction per keyframe [rad] |
| `mapping.backend.gnss_min_status` | int | `0` | Minimum `NavSatStatus.status` for a GNSS factor |
| `mapping.backend.gnss_max_age` | double | `0.15` | Maximum time between the last fix and the keyframe [s] |
| `mapping.backend.gnss_lever_arm` | double[3] | `[0, 0, 0]` | Antenna position in the robot frame [m] |
| `mapping.backend.gnss_huber_k` | double | `1.345` | Huber threshold of the GNSS factors, in sigmas |
| `mapping.rebuild_after_loop` | bool | `false` | v3: after a loop closure that moves the robot more than 0.1 m, the loaded topological nodes (and those on file within 50 m) are cleared and filled again from the resident keyframes' filter features at the corrected poses (~0.2 s on vineyard dataset A), so the filter's map follows the loop during the run |
| `mapping.rebuild_on_export` | bool | `false` | v3 S7b: at shutdown, if loop closures or the pose graph moved the keyframes, the topological map is rebuilt from the keyframes' filter features at their final poses (node contents of the run discarded, nodes allocated / written / released as during the run); the map of the run is kept as `output_map/map_vineslam_before_rebuild.ply` |
| `mapping.backend.use_gnss` | bool | `true` | GNSS factors in the pose graph; `false` for a LiDAR-only graph (odometry, attitude and loop factors), as LeGO-LOAM |
| `loop.enabled` | bool | `false` | v3 S7, requires `mapping.backend` `shadow`/`pose_graph` and `scan_to_map`: at every keyframe the closest keyframe within `loop.search_radius` and `loop.min_time_gap` older is a loop candidate; the newest keyframe's scan is registered against the candidate ± `loop.history_keyframes` (corners and surfaces, no outliers; point-to-point ICP as LeGO-LOAM) and a loop factor (variance = ICP fitness) is added if the fitness is ≤ `loop.max_fitness` and the correction is plausible. With `pose_graph` the particles then take the whole correction at once. `loops` under `graph` in `/vineslam/localization/stats`; `loops` / `loops_rejected` in `/vineslam/graph/markers` |
| `loop.search_radius` | double | `7.0` | [m] |
| `loop.min_time_gap` | double | `30.0` | [s] |
| `loop.history_keyframes` | int | `25` | Keyframes on each side of the candidate in the history submap |
| `loop.max_fitness` | double | `0.3` | Mean squared distance of the scan points to the submap after the registration [m²] (LeGO-LOAM) |
| `loop.reject_degenerate` | bool | `false` | Also refine with the scan-to-map optimiser and reject registrations degenerate in some direction; with LeGO-LOAM's threshold it rejects most good loops between vine rows, so off |
| `loop.refine` | bool | `false` | Use the scan-to-map optimiser's refinement of the ICP result as the loop pose (off = LeGO-LOAM: the ICP result) |
| `loop.max_correction_base` / `loop.max_correction_ratio` | double | `0.5` / `0.02` | Plausibility (not in LeGO-LOAM): the loop's correction of the newest keyframe must stay below base + ratio × path travelled since the candidate [m]; rejects registrations locked onto a neighbouring row. Ratio 0 disables it |
| `loop.sigma_rotation` / `loop.sigma_translation` | double | `0.0` / `0.0` | Loop factor noise [rad] / [m]; 0 = sqrt(ICP fitness) for both (LeGO-LOAM, ~0.3 rad: the loops then bend the map). `loop_closure.yaml`: 0.02 / 0.1 |
| `loop.min_interval` | double | `1.0` | Between attempts [s] |
| `topological_map.folder` | string | `""` | Directory for map storage — must be set explicitly (no in-code default) |
| `topological_map.dimensions.x` | double | `50.0` | Map size in x (meters) |
| `topological_map.dimensions.y` | double | `50.0` | Map size in y (meters) |
| `topological_map.dimensions.square_size` | double | `5.0` | Topological node size (meters) |
| `grid_map.origin.z` | double | `0.0` | Grid map origin z-coordinate |
| `grid_map.height` | double | `10.0` | Grid map height (meters) |
| `grid_map.resolution` | double | `10.0` | Grid map resolution (meters) — this is the value found at the `declare_parameter` call site in `vineslam_localization.cpp`; verify against `vineslam_core::Parameters` defaults before relying on it, the number is unusually coarse for a resolution |

---

## Usage Example

### Launch File Configuration
```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Feature Extractor
        Node(
            package='vineslam_ros',
            executable='vineslam_feature_extractor_node',
            name='vineslam_feature_extractor',
            output='screen',
            parameters=[{
                'lidar_type': 'Velodyne',
                'world_frame_id': 'map',
                'base_frame_id': 'base_link',
                'lidar_frame_id': 'velodyne',
                'robot_dimensions.x': 1.0,
                'robot_dimensions.y': 1.0,
                'robot_dimensions.z': 1.0,
            }],
            remappings=[
                ('lidar_points', '/velodyne_points'),
            ]
        ),
        
        # Localization
        Node(
            package='vineslam_ros',
            executable='vineslam_localization_node',
            name='vineslam_localization',
            output='screen',
            parameters=[{
                               # ROS-related
                'use_sim_time': True,

                # Frame IDs
                'world_frame_id': 'map_nn2',
                'base_frame_id': 'base_link',
                'imu_frame_id': 'imu_link',
                'gps_frame_id': 'gps_link',
                
                # Particle Filter Configuration
                'num_particles': 300,
                'min_translation_update': 0.01,
                'min_rotation_update': 0.001,
                
                # Motion Model Parameters
                'motion_model.sigma_xx': 0.4,
                'motion_model.sigma_yy': 0.4,
                'motion_model.sigma_zz': 0.1,
                'motion_model.sigma_yaw_yaw': 2.0,
                'motion_model.sigma_yaw_trans': 0.5,
                'motion_model.sigma_roll': 0.01,
                'motion_model.sigma_pitch': 0.1,
                
                # GNSS Configuration
                'gnss.datum_latitude': 41.166355599999996,
                'gnss.datum_longitude': -7.5550602,
                'gnss.datum_altitude': 233.504,
                'gnss.heading_offset': 270.0,
                'gnss.use_gnss': False,
                'gnss.use_heading': False,

                # Localization configuration
                'localization.initialization_type': 2,
                
                # Mapping Configuration
                'mapping.enable_mapping': True,
                'topological_map.folder': "/path/to/dev/maps/robot-001/",
                'topological_map.dimensions.x': 150.0,
                'topological_map.dimensions.y': 150.0,
                'topological_map.dimensions.square_size': 20.0,
                'grid_map.origin.z': -0.5,
                'grid_map.height': 25.0,
                'grid_map.resolution': 0.25,
                
                # LiDAR Configuration
                'lidar.use_lidar': True,
                
                # IMU Configuration
                'imu.use_gyro': False,
                'imu.use_imu': False, 
            }],
            remappings=[
                ('odom', '/wheel_odometry'),
                ('imu/data', '/imu/data'),
                ('gps/fix', '/gps/fix'),
                ('gps/heading', '/gps/heading'),
            ]
        ),
    ])
```

### Running VineSLAM
```bash
# Launch complete system (feature extractor + localization)
# Note: run_vineslam.launch.py currently does NOT include lidar_odometry
# (its IncludeLaunchDescription is commented out in the launch file)
ros2 launch vineslam_ros run_vineslam.launch.py

# Or launch individual nodes
ros2 run vineslam_ros vineslam_feature_extractor_node
ros2 run vineslam_ros vineslam_localization_node

# Standalone LiDAR odometry (ICP-based, independent of localization)
ros2 launch vineslam_ros run_lidar_odometry.launch.py
```

### Visualizing in RViz2
```bash
ros2 run rviz2 rviz2
```

Add displays for:
- `/vineslam/localization/pose` - Robot pose
- `/vineslam/localization/particles` - Particle cloud
- `/vineslam/mapping/corners` - Corner map
- `/vineslam/mapping/topological` - Topological map
- `/vineslam/path` - Robot trajectory
- `/vineslam/lidar_odom/pose` - Standalone LiDAR (ICP) odometry pose, when `vineslam_lidar_odometry_node` is running

---

## Topic Remapping

All sensor topics can be remapped through launch files:
```python
remappings=[
    ('lidar_points', '/your_lidar_topic'),
    ('odom', '/your_odom_topic'),
    ('imu/data', '/your_imu_topic'),
    ('gps/fix', '/your_gps_topic'),
    ('gps/heading', '/your_gps_heading_topic'),
]
```

---

## Coordinate Frames

VineSLAM follows [REP-103](https://www.ros.org/reps/rep-0103.html) conventions:

- **map** (world_frame_id): Global fixed frame, typically East-North-Up (ENU)
- **odom**: Odometry frame, continuous but drift-prone
- **base_link**: Robot body frame
- **lidar_frame_id**: LiDAR sensor frame
- **imu_frame_id**: IMU sensor frame  
- **gps_frame_id**: GPS antenna frame

Transform tree: `odom` → `base_link` → `map`
