<div align="center">
  <p align="center">
    <img src="./docs/INESCTEC_MAIN.png" alt="INESC TEC" width="200"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
    <img src="./docs/TRIBE_MAIN.png" alt="TRIBE" width="200"/>
  </p>

# VineSLAM

**LiDAR localization and mapping for agricultural robots: vineyards, orchards and other row crops.**

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)](#installation)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)
[![Version](https://img.shields.io/github/v/tag/INESCTEC/vineslam?label=version)](https://github.com/INESCTEC/vineslam/tags)

<img src="./docs/images/citrusfarm_06_map.png" width="720" alt="VineSLAM map of a citrus orchard (CitrusFarm dataset, sequence 06), coloured by height, with the robot trajectory in red"/>

<sub>Map built by VineSLAM on the public <a href="https://ucr-robotics.github.io/Citrus-Farm-Dataset/">CitrusFarm</a> dataset (sequence 06), coloured by height, with the robot's trajectory in red.</sub>
</div>

---

## Why VineSLAM

Agricultural fields are hard for SLAM: long rows that look the same, canopy that moves with the wind
and changes with the season, uneven terrain, and no buildings or walls to lock onto. VineSLAM is built
for them:

- **Built for rows.** Feature extraction and maps tuned to row crops, where trunks, posts and canopy are
  the main structure, and scan-to-map registration that holds the heading along long, repetitive rows.
- **Two modes.** *SLAM* builds a map (keyframes, pose graph, loop closures); *localization* runs the
  robot in that map for daily operation, with a constant memory footprint.
- **Multi-sensor.** 3D LiDAR (Velodyne, Robosense, Ouster), wheel odometry, IMU and GNSS (optional:
  map aligned to ENU coordinates).
- **Tells the navigation when to trust it.** A localization status (OK / WARN / ERROR) and a pose
  covariance from how well the scan fits the map.
- **Runs on robot computers.** A few milliseconds per scan on average on a laptop CPU
  ([benchmarks](#benchmarks)); no GPU needed.
- **ROS 2 native, with a ROS-free core.** The algorithms (`vineslam_core`) are plain C++ and unit
  tested; `vineslam_ros` wraps them in ROS 2 nodes.

## Benchmarks

VineSLAM is evaluated on public datasets with the scripts in [`benchmarks/`](./benchmarks/README.md):
anyone can download the data, run the same configuration and get the same numbers. GNSS is not given
to VineSLAM in these runs (LiDAR, IMU and wheel odometry only), so the RTK ground truth is an
independent reference.

**CitrusFarm** ([Teng et al., 2023](https://arxiv.org/abs/2309.15332)): citrus orchard in California,
Clearpath Jackal with a Velodyne VLP-16, MicroStrain IMU and wheel odometry; RTK ground truth.

| Sequence | Length | ATE RMSE (3D) | ATE RMSE (horizontal) | Drift over 10 m | Drift over 50 m | Time per scan (mean) |
|---|---|---|---|---|---|---|
| 06 | 357 m | 0.40 m | 0.31 m | 1.2 % | 0.8 % | 3.5 ms |

<sub>SLAM mode with default parameters (`slam.yaml`) plus the robot's frames and LiDAR settings
([`benchmarks/datasets/citrusfarm/`](./benchmarks/datasets/citrusfarm)). ATE: position error at the
GNSS antenna after a yaw + translation alignment, without scale. Drift: error of the displacement over
every 10 m and 50 m of path. Time: laptop CPU (Intel Core i5-11300H). The ground truth has no
orientation, so only positions are compared.</sub>

<p align="center">
  <img src="./docs/images/citrusfarm_06_trajectory.png" width="820" alt="CitrusFarm 06: VineSLAM trajectory against the RTK ground truth, and the position error over time"/>
</p>

More CitrusFarm sequences and other agricultural datasets will be added. To reproduce a result or
evaluate a change:

```bash
benchmarks/download.py citrusfarm 06_14B_Jackal
benchmarks/convert.py citrusfarm 06_14B_Jackal --delete-raw
benchmarks/run.py citrusfarm 06_14B_Jackal
```

## Contents

- [Installation](#installation)
- [Quick start](#quick-start)
- [Setting it up for your robot](#setting-it-up-for-your-robot)
- [Interpreting the output](#interpreting-the-output)
- [Migrating from v2](#migrating-from-v2)
- [Project structure](#project-structure)
- [Version history](#version-history)
- [Contributing](#contributing)
- [Contributors](#contributors) · [Acknowledgments](#acknowledgments) · [License](#license)

---

## Installation

VineSLAM targets **ROS 2 Humble** on Ubuntu 22.04.

1. **Dependencies** (Eigen, Boost, OpenCV, PCL and the ROS 2 packages in the `package.xml` files):
    ```bash
    sudo apt-get update && sudo apt-get install -y \
      ros-humble-desktop libopencv-dev libboost-dev libeigen3-dev libpcl-dev \
      ros-humble-tf2-ros ros-humble-tf2-geometry-msgs ros-humble-rosbag2-cpp
    # or, from the workspace root: rosdep install --from-paths src --ignore-src -r -y
    ```
2. **GTSAM** (optional, for the SLAM pose graph and loop closures; tested with GTSAM 4.3.0):
    ```bash
    sudo apt-get install -y libtbb-dev cmake build-essential
    git clone https://github.com/borglab/gtsam.git && cd gtsam && mkdir build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release \
      -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF
    make -j$(nproc) && sudo make install && sudo ldconfig
    ```
   Without GTSAM VineSLAM still builds (CMake prints `vineslam_backend: GTSAM not found`): localization
   is unaffected, and SLAM runs without pose graph or loop closures (set
   `mapping.pose_graph.enabled: false`). Robots that only localize can build with
   `-DVINESLAM_WITH_GTSAM=OFF`.
3. **Clone and build**:
    ```bash
    cd <ros2_ws>/src
    git clone https://github.com/INESCTEC/vineslam -b master
    cd <ros2_ws>
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
    source install/setup.bash
    ```
   Unit tests: `colcon test --packages-select vineslam_core && colcon test-result --verbose`.

## Quick start

```bash
# Build a map (written to the map folder when you stop the launch with Ctrl-C)
ros2 launch vineslam_ros slam.launch.py

# Localize in that map
ros2 launch vineslam_ros localization.launch.py

# RViz
rviz2 -d $(ros2 pkg prefix vineslam_ros)/share/vineslam_ros/config/vineslam.rviz
```

The fastest way to see VineSLAM run on real data is the [benchmark](#benchmarks) above: it downloads
a public sequence and runs it with `--rviz`. Its
[dataset folder](./benchmarks/datasets/citrusfarm) is also a complete example of what a new robot
needs (topics, transforms, parameters).

## Setting it up for your robot

| What | Where |
|---|---|
| Parameters you normally adjust (frames, LiDAR type, robot box, motion model, IMU, GNSS datum, map size, keyframes, scan-to-map, pose graph, loop closures), with comments | [`vineslam_ros/config/slam.yaml`](./vineslam_ros/config/slam.yaml), [`localization.yaml`](./vineslam_ros/config/localization.yaml) |
| Sensor topic remappings and the map folder (default `~/vineslam_maps/map/`) | top of [`slam.launch.py`](./vineslam_ros/launch/slam.launch.py), [`localization.launch.py`](./vineslam_ros/launch/localization.launch.py) |
| LiDAR and IMU mounting | TF: `base_frame_id` → `lidar_frame_id` / `imu_frame_id` |
| Every topic, frame and parameter | [`docs/interfaces.md`](./docs/interfaces.md) |

Supported sensors:
- **3D LiDAR**: Velodyne, Robosense, Ouster (`lidar_type`), `sensor_msgs/PointCloud2`.
- **Wheel odometry**: `nav_msgs/Odometry`.
- **IMU** (optional): `sensor_msgs/Imu`, for roll and pitch.
- **GNSS** (optional): `sensor_msgs/NavSatFix`; aligns the map to ENU.

**SLAM.** When the launch is stopped the map is written to the map folder (up to a couple of minutes on
large maps): `output_map/map_keyframes.ply` is the point cloud map for viewing;
`nodes/keyframe_map_<n>.bin` hold the same clouds per topological node, for the localization; and
`keyframes.txt` has the final keyframe poses.

**Localization.** Use the same frames, sensors and LiDAR settings the map was built with. The initial
pose comes from `localization.initialization_type`: `0` an interactive marker in RViz, `1` the last pose
of the previous run (saved every `localization.last_pose_period` while the status is OK), `2` a fixed
pose from a file in the map folder; `1` and `2` fall back to the marker if the file is missing.

**Nodes.** The launch files start two nodes; a third one is standalone:
- `vineslam_feature_extractor_node`: corner, planar and ground features from the raw point cloud.
- `vineslam_localization_node`: particle filter, scan-to-map optimisation, mapping and pose graph.
- `vineslam_lidar_odometry_node`: scan-to-scan LiDAR odometry (ICP), independent of the others.

---

## Interpreting the output

### Is localization healthy?
`vineslam_localization_node` publishes `/vineslam/localization/current_state` (`std_msgs/String`) on every update, one of:

| Value | Meaning |
|-------|---------|
| `VINESLAM_INITIALIZING` | Particle filter not yet initialized (waiting for the configured `localization.initialization_type`) |
| `VINESLAM_OK` | Status OK or WARN (see below) |
| `VINESLAM_ERROR` | Status ERROR, or no odometry for `status.stale_timeout`: treat the current pose estimate as unreliable |

The level comes from `/vineslam/localization/status` (`diagnostic_msgs/DiagnosticStatus`, published at every update, with the reason in `message` and the values behind it in `values`):

| Level | When (defaults in `config/localization.yaml`, `status.*`) |
|-------|------|
| ERROR | the scan no longer fits the map (registration residual above 0.15 m, median over 2 s), no applied map correction during 5 s of motion, no LiDAR update for 1 s, no odometry for 1 s |
| WARN | residual above 0.12 m, little map around the robot (less than 20 % of the scan's surfaces matched, median over 5 s), no correction during 2 s of motion, not yet registered against the map |
| OK | none of these |

A level stays until its conditions have been clear for 5 s. The particle spread is not used: the
scan-to-map corrections move the particles rigidly, so it stays at millimetres even when the robot is
lost. The thresholds were set on vineyard data: check them on your site and season. The pose covariance
(`/vineslam/localization/pose`) follows the same logic: the covariance of the last applied registration
with floors (`status.min_sigma_*`), growing with the distance since that correction (`status.drift_*`),
at least `status.error_sigma_*` while ERROR.

### Statistics topics (JSON)
All `*/stats` topics are `std_msgs/String` carrying a flat JSON object, published on every processing cycle unless noted:

**`/vineslam/features/stats`** (feature extractor):
```json
{"corners": 120, "planars": 340, "planars_less_flat": 210, "ground_points": 5200}
```
Counts of features extracted from the current LiDAR scan. A sustained drop toward 0 usually means the LiDAR input stopped or the environment is too feature-poor for the current thresholds.

**`/vineslam/localization/stats`** (localization node):
```json
{"processed_updates": 42, "last_processing_time_ms": 18.3, "rss_mb": 183.0,
 "scan_to_map": {"applied": 40, "rejected": 0, "surfaces": 650, "surface_fraction": 0.64, "surface_residual": 0.052, ...},
 "since_applied": {"lidar_updates": 0, "distance": 0.0, "time": 0.0},
 "status": {"level": "OK", "residual": 0.052, "overlap": 0.64, "sigma_xy": 0.05, "sigma_yaw": 0.0087}, ...}
```
`status` is what drives `current_state` above; the full field list is in [`docs/interfaces.md`](./docs/interfaces.md).

**`/vineslam/mapping/stats`** (localization node, only when `mapping.enable_mapping: true`, published every 5 s):
```json
{"corners": {"processed": 500, "inserted": 80, "updated": 400, "rejected": 20},
 "planars": {"processed": 1200, "inserted": 150, "updated": 1040, "rejected": 10},
 "map_queries": {"total": 3000, "failed": 12}}
```
A high `rejected` or `failed` ratio suggests the topological/grid map parameters (`topological_map.*`, `grid_map.*`) don't match the actual environment scale.

**`/vineslam/lidar_odom/stats`** (standalone LiDAR odometry node):
```json
{"total_frames": 1000, "successful_frames": 987, "failed_frames": 13,
 "success_rate": 0.987, "avg_rms_error": 0.021, "avg_processing_time_ms": 12.4,
 "current_corners": 118, "current_planars": 305}
```
`avg_rms_error` is the ICP registration residual: a sudden jump usually means a bad frame-to-frame match (fast motion, feature-poor scan, or a wrong initial guess).

### RViz2
A spread-out or bimodal `/vineslam/localization/particles` cloud is an unresolved initialization ambiguity (the optimiser then waits for a unimodal filter: no corrections, WARN then ERROR).

---

## Migrating from v2
Full detail in [`docs/CHANGELOG.md`](./docs/CHANGELOG.md) (3.0.0); interfaces in [`docs/interfaces.md`](./docs/interfaces.md).

- **Maps must be rebuilt with v3 SLAM.** The localization optimises against the keyframe maps the v3 SLAM exports (`nodes/keyframe_map_<n>.bin`, `keyframes.txt`); a v2 map still loads, but with a warning and without the scan-to-map optimisation.
- **Launch and parameter files**: `launch/slam.launch.py` + `config/slam.yaml` (build a map) and `launch/localization.launch.py` + `config/localization.yaml` (localize in it). Many v2 parameters are gone or are now constants: the node logs a warning for each one still given, and ignores it.
- **`current_state`** keeps its values, but `VINESLAM_ERROR` now follows the localization status (the scan no longer fits the map, no map correction while moving, no LiDAR or odometry) instead of the particle spread, which stayed at millimetres even when lost. Details in [Is localization healthy?](#is-localization-healthy).
- **Topics**: new `/vineslam/localization/status` (`diagnostic_msgs/DiagnosticStatus`); `/vineslam/localization/pose` now carries a covariance from the registration; `/vineslam/path` and `/vineslam/scan_to_map/map_released` removed; `/vineslam/features/less_flat_lego` renamed `/vineslam/features/less_flat_ground`. The RViz and debugging outputs are only built when subscribed.
- **Map folder in localization** is only read, except `vineslam_last_pose.txt` (saved every `localization.last_pose_period` while the status is OK).

---

## Project structure

| Folder/File | Description |
|---|---|
| `vineslam_core/` | The algorithms: feature extraction, particle filter, scan-to-map optimisation, maps, pose graph (plain C++, no ROS), with unit tests |
| `vineslam_ros/` | ROS 2 nodes, launch files (`launch/`) and parameter files (`config/`) |
| `vineslam/` | ROS 2 metapackage |
| `benchmarks/` | Download, run and evaluation of VineSLAM on public datasets ([README](./benchmarks/README.md)) |
| `scripts/` | `monitor/monitor_report.py`: summary of the files written by the on-robot monitor |
| `docs/` | ROS 2 interfaces (`interfaces.md`), `CHANGELOG.md` and the images of this README |
| `Doxyfile` | Doxygen configuration for the code documentation |

## Version history

Full list of changes in [`docs/CHANGELOG.md`](./docs/CHANGELOG.md).

| Version | Release date | Highlights |
|---|---|---|
| [v3.0.1](https://github.com/INESCTEC/vineslam/releases/tag/v3.0.1) | 2026-12-14 | &bull; Fix: roll and pitch vibrated with IMUs that repeat timestamps (ATE on CitrusFarm 06: 0.98 m → 0.40 m) <br> &bull; Benchmarks on public datasets (`benchmarks/`), first results on CitrusFarm |
| [v3.0.0](https://github.com/INESCTEC/vineslam/releases/tag/v3.0.0) | 2026-12-11 | &bull; First open-source release of v3; validated on a robot in permanent localization <br> &bull; Scan-to-map optimisation in SLAM and localization <br> &bull; Keyframes per topological node with constant memory; pose graph with loop closures (GTSAM) <br> &bull; GNSS: map → ENU alignment in the pose graph, maps exported in ENU <br> &bull; Localization status for the navigation (OK / WARN / ERROR, pose covariance) <br> &bull; On-robot monitor (CPU / RAM, sensor rates, localization health, IMU tilt bias) |
| v2.0.0 | 2025-11-11 | &bull; ROS 2 Humble <br> &bull; Modular architecture: separate ROS 2 nodes for feature extraction and SLAM <br> &bull; Faster particle filter with fewer features <br> &bull; LiDAR-only estimation of roll, pitch and z from the ground plane |
| v1.0.0 | 2024-11-11 | &bull; ROS 2 Foxy <br> &bull; IMU, GNSS, 3D LiDAR and 2D odometry |

## Contributing

Issues and pull requests are welcome.

- **Bugs**: open an issue with the VineSLAM version, your sensors and, if you can, a short bag or the
  output of `/vineslam/localization/stats` and `/vineslam/localization/status`.
- **Code**: follow [`.clang-format`](./.clang-format), add unit tests in `vineslam_core/test/` for
  algorithm changes, and check that `colcon test` passes. Commit messages follow
  [Conventional Commits](https://www.conventionalcommits.org/) (`fix(localization): ...`).
- **Changes to localization or mapping**: run a [benchmark](#benchmarks) before and after, and include
  both results in the pull request.

## Contributors

| Name | Email |
|---|---|
| **André Silva Aguiar** | [andre.s.aguiar@inesctec.pt](mailto:andre.s.aguiar@inesctec.pt) |
| Filipe Neves dos Santos | [fbsantos@inesctec.pt](mailto:fbsantos@inesctec.pt) |

## Acknowledgments
This software was funded and developed under the following projects:

- [SCORPION](https://scorpion-h2020.eu/): a safe and autonomous precision spraying tool integrated into a modular unmanned tractor, to increase spraying efficiency while reducing human and animal exposure to pesticides, water usage and labour costs.
- [ROMOVI](https://www.inesctec.pt/en/projects/romovi#about): robotic components and a modular mobile platform for hillside vineyards, able to autonomously execute monitoring and logistics operations.
- [ROSIN](https://www.rosin-project.eu/): ROS-Industrial quality-assured robot software components.

<div align="center">
    <p align="center">
      <img src="https://scorpion-h2020.eu/wp-content/uploads/2023/03/logo-scorpion-simple.png" width="150"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
      <img src="http://rosin-project.eu/wp-content/uploads/rosin_ack_logo_wide.png" width="150"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
      <img src="https://www.advid.pt/uploads/PROJETOS/projetos-logos/L7-P1-ROMOVI-Logo_01.png" width="150"/>
    </p>
</div>

<div align="center">
    <p align="center">
      <img src="https://repositorio.inesctec.pt/logos/compete.png" width="150"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
      <img src="https://repositorio.inesctec.pt/logos/norte2020/portugal2020.svg" width="150"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
      <img src="https://repositorio.inesctec.pt/logos/ue-feder_cor.jpg" width="150"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
      <img src="https://repositorio.inesctec.pt/logos/logo_cores.jpg" width="150"/>
    </p>
</div>

## License

VineSLAM is licensed under the **GNU General Public License v3.0** (or any later version); see
[LICENSE](LICENSE). A commercial license is also available from INESC TEC for industrial projects that
do not wish to use the GPL.
