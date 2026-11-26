# VineSLAM - ROS2 Interfaces

## Architecture Overview

VineSLAM v2.0.0 features a modular architecture with three main nodes:

- **`vineslam_feature_extractor_node`**: Processes raw LiDAR data and extracts features
- **`vineslam_lidar_odometry_node`**: ICP-based scan-to-scan LiDAR odometry, providing frame-to-frame motion estimates from extracted features (standalone, does not require the localization node)
- **`vineslam_localization_node`**: Performs particle filter localization using multi-sensor fusion
- **`vineslam_monitor_node`** (optional): light on-robot recording of CPU / RAM, sensor rates, processing times and localization health in rotated files, for diagnosing problems afterwards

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
| `/vineslam/features/corners_less_sharp` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Only with `features.dense_sets`: less-sharp edges (base frame) |
| `/vineslam/features/outliers` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Only with `features.dense_sets`: outlier cloud (x, y, z; base frame) |
| `/vineslam/features/less_flat_ground` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Only with `features.dense_sets`: less flat, ground included (base frame) |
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
| `features.dense_sets` | bool | `false` | Feature extractor (v3 S4; `true` in `config/slam.yaml` and `config/localization.yaml`, needed by the scan-to-map optimisation): also extract and publish the dense sets on `vineslam/features/corners_less_sharp` (20 edges per sub-region, including the corners), `vineslam/features/outliers` (points of the rejected segments above the ground rows, every 5th column) and `vineslam/features/less_flat_ground` (less flat with the ground, ground mask: every pair of ground rows within 10°). The less-sharp edges are marked as corners, so the planars change slightly; `planars_less_flat` then leaves the ground-mask points out |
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

### `vineslam_monitor_node`

Optional (`localization.launch.py monitor:=true`, bag launches `monitor:=true [monitor_dir:=<folder>]`; parameters in `config/monitor.yaml`). Writes one gzip JSON-lines file per window in `<output_dir>/<YYYY-MM-DD>/<HHMMSS>Z.jsonl.gz` (UTC; a restart in the same window adds `.1`, `.2`, ...), the oldest deleted above `max_disk_mb`. Lines (`type`): `header` once per file; `sample` every `sample_period_s` (machine CPU / load / memory / temperature / Raspberry Pi throttling flags / free disk, CPU / RSS / threads of each process in `process_names`, rates of `rate_topics`, localization processing and scan-to-map times, pose age, status level and values, cumulative counters as increments, pose and travelled distance, feature counts); `raw` every `raw_stats_period_s` (the whole localization and feature stats JSON); `event` (status level and `current_state` changes — a status change carries how long the previous level lasted and its time per reason, `previous_s` / `previous_reasons`, since the reason can change or alternate within a level — IMU tilt bias detected / cleared (`imu_tilt_bias`, `imu_tilt_bias_cleared`, with a WARN in the log), WARN / ERROR logs of the VineSLAM loggers — messages differing only in their numbers once per window, then counted — processes started / stopped / restarted, sensors stopped / resumed, pose jumps > 5 m, monitor stopped); `summary` at the end of every window (also the time per status reason, `status_reasons`). Data readable from the file at most `flush_period_s` late, also after a crash. Publishes nothing. Read the files with `scripts/monitor/monitor_report.py [folder]` (per window: status time, CPU / RAM, rates, times, IMU tilt, repeated logs, events). On the test robot replay of 2026-11-06 (laptop, LiDAR still counted then): 2.5 % of one core, 19 MB RSS, ~60 kB per 5 min window.

#### Subscribed Topics
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `vineslam/localization/stats` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | Processing and scan-to-map times, health values, counters; whole JSON in the `raw` lines |
| `vineslam/features/stats` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | Scans processed (the LiDAR rate) and feature counts |
| `vineslam/localization/status` | [diagnostic_msgs/DiagnosticStatus](https://docs.ros2.org/humble/api/diagnostic_msgs/msg/DiagnosticStatus.html) | Status level per sample and per window; level changes as events with the message and values |
| `vineslam/localization/current_state` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | State changes as events |
| `vineslam/localization/pose` | [geometry_msgs/PoseWithCovarianceStamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseWithCovarianceStamped.html) | Pose, travelled distance, pose age (receipt time − stamp) |
| `/rosout` | [rcl_interfaces/Log](https://docs.ros2.org/humble/api/rcl_interfaces/msg/Log.html) | WARN / ERROR of the loggers whose name contains `log_name_filter` |
| each of `rate_topics` (default `imu/data`, `odom`) | any (generic subscription, type taken from the graph) | Only counted (rate, kB/s), never deserialized. The LiDAR is not counted by default: the subscription would make DDS deliver every cloud to one more process |

#### Parameters
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `output_dir` | string | `~/.ros/vineslam_monitor` | Output folder (`~` expanded); inside a container it must be on a persistent volume |
| `window_s` | double | `300.0` | One file per window [s], aligned to multiples of it (UTC) |
| `sample_period_s` | double | `1.0` | One `sample` line per period [s] |
| `flush_period_s` | double | `10.0` | Data readable from the file at most this late [s] |
| `raw_stats_period_s` | double | `10.0` | Whole stats JSON every [s] |
| `process_refresh_s` | double | `5.0` | Process look-up period (start / stop / restart detection) [s] |
| `max_disk_mb` | double | `500.0` | Oldest files deleted above this size of `output_dir` [MB] |
| `sensor_timeout_s` | double | `2.0` | A counted topic without messages for this long (wall time) is reported stopped [s] |
| `max_events_per_window` | int | `500` | Further events in the window only counted (`events_dropped`) |
| `process_names` | string[] | `["vineslam_feature_extractor_node", "vineslam_localization_node", "vineslam_lidar_odometry_node", "vineslam_monitor_node"]` | Executables whose CPU / RSS / threads are recorded (by the basename of the first command-line argument) |
| `rate_topics` | string[] | `["imu/data", "odom"]` | Topics only counted; remapped to the robot's topics in the launch |
| `log_name_filter` | string | `vineslam` | `/rosout` WARN / ERROR recorded for logger names containing it (empty: all) |
| `tilt_bias.window_s` | double | `60.0` | IMU tilt bias: scan-to-map roll / pitch corrections taken into account [s]. In a map, a wrong IMU mounting makes every scan be corrected by about the same roll / pitch |
| `tilt_bias.min_corrections` | int | `100` | Fewer corrections in the window: no decision (state kept) |
| `tilt_bias.warn_deg` | double | `2.0` | \|median roll\| or \|median pitch\| correction above: `imu_tilt_bias` [deg] |
| `tilt_bias.clear_deg` | double | `1.0` | Both below: `imu_tilt_bias_cleared` [deg] |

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
| `/vineslam/localization/pose` | [geometry_msgs/PoseWithCovarianceStamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseWithCovarianceStamped.html) | Estimated robot pose; covariance from the last applied scan-to-map registration with floors, growing with the distance since that correction, inflated while the status is ERROR (`status.*`) |
| `/vineslam/localization/particles` | [geometry_msgs/PoseArray](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseArray.html) | Particle filter particle cloud (only built when subscribed) |
| `/vineslam/localization/stats` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | Particle filter statistics (JSON). `scan_to_map` (SLAM and localization; `multimodal`: localization updates not optimised because the particle filter is not unimodal; `limited`: localization corrections above 0.5 m / 3° applied capped to those limits; `scan_corners` / `scan_surfaces`: scan features given to the optimiser, `surface_fraction`: surface correspondences / scan surfaces (overlap with the map), `corner_residual` / `surface_residual`: mean unweighted point-to-line / point-to-plane distance of the correspondences at the last iteration [m]); `since_applied` (`lidar_updates`, odometry `distance` [m] and `time` while moving [s] since the last applied scan-to-map correction, −1 before the first; a parked robot does not update the filter and its pose does not degrade); `since_lidar_update`: time since the last update with a LiDAR scan [s]; `status`: `level`, filtered `residual` and `overlap`, `sigma_xy`, `sigma_yaw` of the published covariance; `pose_uncertainty`: particle spread (not a confidence). In localization only, `prior_local_map`: the scan-to-map local map made of the keyframe maps of the topological nodes in memory (`nodes`, `corners`, `surfaces`, `build_ms`) |
| `/vineslam/localization/current_state` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | `VINESLAM_INITIALIZING`, `VINESLAM_OK` (status OK or WARN) or `VINESLAM_ERROR` (status ERROR or no odometry); read by the navigation stack |
| `/vineslam/localization/status` | [diagnostic_msgs/DiagnosticStatus](https://docs.ros2.org/humble/api/diagnostic_msgs/msg/DiagnosticStatus.html) | Localization confidence for the navigation: level OK / WARN / ERROR (`status.*` parameters, see the README), the reason in `message`, and `values`: `residual`, `overlap`, `since_correction`, `distance_since_correction`, `since_lidar`, `sigma_x`, `sigma_y`, `sigma_yaw`. At every update; every 0.5 s while the odometry is missing (ERROR) |
| `/vineslam/localization/correspondences` | [visualization_msgs/MarkerArray](https://docs.ros2.org/humble/api/visualization_msgs/msg/MarkerArray.html) | Feature correspondences visualization (only computed when subscribed) |
| `/vineslam/keyframes` | [geometry_msgs/PoseArray](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseArray.html) | Only with `mapping.enable_mapping`: poses of all keyframes, republished when one is created (transient local) |
| `/vineslam/scan_to_map/pose` | [geometry_msgs/PoseStamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseStamped.html) | Pose optimised by the scan-to-map step from the dominant particle cluster, before it is applied to the particles (only when subscribed) |
| `/vineslam/scan_to_map/map` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Only with `scan_to_map.publish_map`: the optimiser's local map, i.e. the latest keyframes (SLAM) or the keyframe maps of the nodes in memory (localization), when rebuilt (transient local) |
| `/vineslam/scan_to_map/map_global` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Only with `scan_to_map.publish_map`: the whole map of the keyframe clouds at their current (pose graph) poses, voxel 0.4 m, republished after every loop closure and every 30 keyframes (node files read one at a time; transient local). In localization: the keyframe maps of the whole map, once at start-up |
| `/vineslam/graph/markers` | [visualization_msgs/MarkerArray](https://docs.ros2.org/humble/api/visualization_msgs/msg/MarkerArray.html) | Only with `mapping.pose_graph.enabled`: graph nodes (coloured by the correction to the PF pose), PF edges, corrections, GNSS fixes, links and 2σ discs, loop closures (`loops` green, latest rejected attempts `loops_rejected` red) (transient local) |
| `/vineslam/graph/path` | [nav_msgs/Path](https://docs.ros2.org/humble/api/nav_msgs/msg/Path.html) | Only with `mapping.pose_graph.enabled`: optimised keyframe poses (transient local) |
| `/vineslam/graph/pf_path` | [nav_msgs/Path](https://docs.ros2.org/humble/api/nav_msgs/msg/Path.html) | Only with `mapping.pose_graph.enabled`: PF keyframe poses (transient local) |

**Mapping Outputs:**
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/vineslam/mapping/corners` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Global corner feature map (every 0.5 s, only when subscribed) |
| `/vineslam/mapping/planars` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Global planar feature map (every 0.5 s, only when subscribed) |
| `/vineslam/mapping/ground` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Global ground plane map (every 0.5 s, only when subscribed) |
| `/vineslam/mapping/topological` | [visualization_msgs/MarkerArray](https://docs.ros2.org/humble/api/visualization_msgs/msg/MarkerArray.html) | Topological map visualization (every 0.5 s, only when subscribed) |
| `/vineslam/mapping/stats` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | Mapping statistics (published every 5s): JSON with `corners`/`planars` (processed, inserted, updated, rejected), `ground` (processed, inserted, rejected) and `map_queries` (total, failed) |

**Debug Outputs:**
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/vineslam/input/gps` | [geometry_msgs/PoseStamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseStamped.html) | GPS measurements in map frame (only when subscribed) |
| `/vineslam/input/odom` | [nav_msgs/Odometry](https://docs.ros2.org/humble/api/nav_msgs/msg/Odometry.html) | Processed odometry data, map frame (only when subscribed) |
| `/vineslam/imu/attitude` | [geometry_msgs/Vector3Stamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/Vector3Stamped.html) | IMU attitude in `base_frame_id` from the gyro + accelerometer complementary filter: `x` = roll, `y` = pitch [rad, REP-103], `z` unused. Published for every IMU message once the IMU → base TF is available |

#### Transform Frames
- **Broadcasts**: `base_frame_id` → `world_frame_id` (map)
- **Listens**: `odom` → `base_frame_id`, `base_frame_id` → `imu_frame_id`, `base_frame_id` → `gps_frame_id`
- **Requires** `base_frame_id` → IMU message `frame_id` (static) for attitude estimation; without it the attitude estimator stays disabled and a throttled warning is logged

---

## Parameters Reference

Algorithm constants that were parameters before the v3 cleanup (correspondence fitting, robust cost, attitude estimator, pose-graph noise, scan-to-map and loop-closure thresholds) are now fixed in the code (`vineslam_localization.h` and the core configuration structs); if a parameter file still gives one, the node warns that the value is ignored.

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
| `scan_to_map.publish_map` | bool | `false` | Publish the optimiser's local map on `/vineslam/scan_to_map/map` (at most every 2 s, when rebuilt) and the whole keyframe map at the current poses on `/vineslam/scan_to_map/map_global` (after loop closures and every 30 keyframes; `global_map_ms` in the stats). `true` in `config/slam.yaml`; `false` in `config/localization.yaml` (robots), forced `true` by the bag launches with `localize_in:=` |
| `status.warn_residual` / `status.error_residual` | double | `0.12` / `0.15` | Registration residual (median over `status.residual_window`, 2 s) for WARN / ERROR [m] |
| `status.warn_overlap` | double | `0.2` | Share of the scan's surfaces matched in the map (median over `status.overlap_window`, 5 s) below which WARN |
| `status.warn_since_correction` / `status.error_since_correction` | double | `2.0` / `5.0` | Time moving (filter updates) without an applied scan-to-map correction for WARN / ERROR [s]; a parked robot does not count |
| `status.error_since_lidar` | double | `1.0` | Time without a LiDAR update for ERROR [s] |
| `status.hold` | double | `5.0` | A level stays until its conditions are clear for this long [s] |
| `status.stale_timeout` | double | `1.0` | No odometry for this long: ERROR [s] |
| `status.min_sigma_xy` / `min_sigma_z` / `min_sigma_angle` | double | `0.05` / `0.05` / `0.0087` | Floors of the pose covariance [m, rad] |
| `status.drift_xy` / `drift_yaw` | double | `0.05` / `0.0087` | Growth of the pose sigmas per metre since the last correction |
| `status.error_sigma_xy` / `error_sigma_yaw` | double | `1.0` / `0.0873` | Pose sigmas at least these while ERROR [m, rad] |

### Motion Model (2D)
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `motion_model.sigma_xx` | double | `0.02` | Noise in X per unit translation distance |
| `motion_model.sigma_yy` | double | `0.02` | Noise in Y per unit translation distance |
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
| `gnss.use_gnss` | bool | `true` | Enable GPS position measurements. Without the pose graph they weight the particles and the map frame is the ENU frame of the datum (the filter starts at the first fix, initial yaw from the track or the heading topic). With `mapping.pose_graph.enabled` mapping starts at the first odometry in the robot's start frame, the GNSS enters the graph and the graph estimates the map → ENU transform from all the fixes (from 10 m of spread fixes, or from the first fix and a `gps/heading`); the map is exported in ENU |
| `gnss.use_heading` | bool | `true` | Enable GPS heading measurements (`gps/heading`, dual antenna): the initial yaw without the pose graph (unless `gnss.init_heading_from_track`), a heading factor on the map → ENU transform with it |
| `gnss.init_heading_from_track` | bool | `false` | Without the pose graph: initial yaw from the GNSS track over a straight stretch instead of the heading topic (for receivers without a usable heading); with the pose graph it has no effect (the transform comes from all the fixes). Straightness from the fixes, forward/reversing from the odometry translation |
| `gnss.init_track_distance` | double | `3.0` | Length of the straight stretch for the track heading [m] |
| `gnss.init_track_max_deviation` | double | `0.1` | Maximum distance of the stretch's fixes to its chord [m]; otherwise a new stretch starts |

### IMU Configuration
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `imu.use_gyro` | bool | `true` | Enable gyroscope constraint in the motion model |
| `imu.gyro_bias` | bool | `false` | Learn the gyroscope bias while the wheel odometry reports the robot stopped (\|v\|, \|ω\| < 0.01) and remove it from the attitude estimator and from the motion-model yaw. Without it a bias b causes a steady roll/pitch error ≈ b · 1.5 s (the attitude time constant) |

### LiDAR Configuration
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|

### Localization
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `localization.initialization_type` | int | `0` | Initialization: `0` → interactive marker initialization, `1` → initialization with last pose estimated during last execution (`vineslam_last_pose.txt` in the map folder), `2` → initialization with fixed pose stored in a file (`vineslam_fixed_pose.txt`). Types `1` and `2` fall back to the interactive marker, with an ERROR log, when the file is missing or invalid; with `gnss.use_gnss` the marker moves to the first GNSS pose |
| `localization.last_pose_period` | double | `5.0` | Saves the pose to `vineslam_last_pose.txt` every period [s] and at shutdown (see `localization.last_pose_only_ok`); written to a temporary file and renamed. `0`: only at shutdown |
| `localization.last_pose_only_ok` | bool | `true` | `true`: the last pose is saved only while the status is OK (the file keeps the last trusted pose); `false`: saved in any status, so a move while the status is not OK is never lost |

### Mapping
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `mapping.enable_mapping` | bool | `false` | Enable **map building**, or perform **Localization-only** with a previously built map. With mapping, keyframes are created every `mapping.keyframes.min_distance` and only their scans enter the map |
| `mapping.keyframes.min_distance` | double | `1.0` | Translation since the last keyframe that creates a new one [m] (rotation alone does not create one) |
| `mapping.pose_graph.enabled` | bool | `true` | With `mapping.enable_mapping` and a build with GTSAM (`VINESLAM_WITH_GTSAM`): keyframe pose graph (iSAM2) with PF edges, gravity factors from the PF roll/pitch at each keyframe, GNSS factors (with `gnss.use_gnss`; the GNSS then does not weight the particles, and one more variable, the map → ENU transform, is estimated: `aligned`, `alignment` (x, y, z, yaw) and `headings` under `graph` in the stats; the GNSS markers appear once it is estimated; at shutdown the keyframes are taken to ENU before the rebuild) and loop closures, published on `/vineslam/graph/*`; at every keyframe the particles are moved rigidly by the graph correction, at most 0.2 m / 0.0175 rad per keyframe. `graph` object in `/vineslam/localization/stats`. After a loop that moves the robot > 0.1 m the topological nodes around it are rebuilt from the keyframes, and at shutdown the whole map is rebuilt from the keyframes at their final poses (the run's map kept as `map_vineslam_before_rebuild.ply`) |
| `mapping.pose_graph.gnss_sigma_z` | double | `0.1` | GNSS factor vertical sigma [m] (set it large when the receiver gives no altitude) |
| `mapping.pose_graph.gnss_sigma_xy_min` | double | `0.0` | Floor of the horizontal sigma of the GNSS factors [m] (consecutive fixes have correlated errors) |
| `mapping.pose_graph.gnss_min_status` | int | `0` | Minimum `NavSatStatus.status` for a GNSS factor |
| `mapping.pose_graph.gnss_lever_arm` | double[3] | `[0, 0, 0]` | Antenna position in the robot frame [m] |
| `loop.enabled` | bool | `false` | v3 S7, requires `mapping.pose_graph.enabled`: at every keyframe the closest keyframe within 7 m and 30 s older is a loop candidate; the newest keyframe's scan is registered against the candidate ± 25 keyframes (corners and surfaces, no outliers; point-to-point ICP) and a loop factor (sigmas 0.02 rad / 0.1 m) is added if the fitness is ≤ 0.3 m² and the correction is plausible (≤ 0.5 m + 2 % of the path since the candidate, against neighbouring rows); at most one attempt per second. With `pose_graph` the particles then take the whole correction at once. `loops` under `graph` in `/vineslam/localization/stats`; `loops` / `loops_rejected` in `/vineslam/graph/markers` |
| `topological_map.folder` | string | `""` | Directory for map storage — must be set explicitly (no in-code default) |
| `topological_map.dimensions.x` | double | `50.0` | Map size in x (meters) |
| `topological_map.dimensions.y` | double | `50.0` | Map size in y (meters) |
| `topological_map.dimensions.square_size` | double | `5.0` | Topological node size (meters) |
| `grid_map.origin.z` | double | `0.0` | Grid map origin z-coordinate |
| `grid_map.height` | double | `10.0` | Grid map height (meters) |
| `grid_map.resolution` | double | `10.0` | Grid map resolution (meters) — this is the value found at the `declare_parameter` call site in `vineslam_localization.cpp`; verify against `vineslam_core::Parameters` defaults before relying on it, the number is unusually coarse for a resolution |

---

## Usage Example

### Launch and parameter files

| Mode | Launch file | Parameter file |
|---|---|---|
| SLAM (build a map) | `vineslam_ros/launch/slam.launch.py` | `vineslam_ros/config/slam.yaml` |
| Localization only (in a map built before) | `vineslam_ros/launch/localization.launch.py` | `vineslam_ros/config/localization.yaml` |
| Validation datasets | `vineslam_ros/launch/rosbags/<bag>.launch.py` | `config/slam.yaml` + `vineslam_ros/config/rosbags/<bag>.yaml` (+ `config/rosbags/experiments/`) |

The parameter files list the parameters normally adjusted for a robot, with comments; the tables
above describe them all. The sensor topic remappings and the map folder (written by SLAM, loaded
for localization) are at the top of each launch file.

### Running VineSLAM
```bash
# SLAM
ros2 launch vineslam_ros slam.launch.py

# Localization only, in that map
ros2 launch vineslam_ros localization.launch.py

# A validation dataset (plays the bag, opens RViz)
ros2 launch vineslam_ros the dataset set-up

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
- `/vineslam/lidar_odom/pose` - Standalone LiDAR (ICP) odometry pose, when `vineslam_lidar_odometry_node` is running

---

## Topic Remapping

The sensor topics are remapped in `slam.launch.py` / `localization.launch.py` (defaults below):
```python
remappings=[
    ('lidar_points', '/velodyne_points'),   # feature extractor
    ('imu/data', '/imu/data'),
    ('odom', '/odom'),
    ('gps/fix', '/gps/fix'),                # localization, used if gnss.use_gnss
    ('gps/heading', '/gps/heading'),        # localization, used if gnss.use_heading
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
