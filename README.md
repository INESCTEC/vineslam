<div align="center">
  <p align="center">
    <img src="./docs/INESCTEC_MAIN.png" alt="Logotipo Instituição A" width="200"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; <!-- Espaço entre as imagens -->
    <img src="./docs/TRIBE_MAIN.png" alt="Logotipo Instituição B" width="200"/>
  </p>
</div>

# VineSLAM

**A modular multi-sensor SLAM system for robust localization and mapping in agricultural environments.**

## Overview

**VineSLAM** is a LiDAR-based localization and mapping system (particle filter plus scan-to-map optimisation) specifically designed for challenging outdoor agricultural environments such as vineyard corridors, orchards, and field robotics applications. Built on ROS2 Humble, VineSLAM combines advanced LiDAR feature extraction with multi-sensor fusion to deliver robust 6-DOF pose estimation in perceptually challenging scenarios.

#### Key Features

##### Modular Architecture
- **Sensor-agnostic core** (`vineslam_core`): Pure C++ mathematical algorithms independent of ROS2
- **ROS2 interface layer** (`vineslam_ros`): Clean separation between algorithms and middleware
- **Plug-and-play components**: Feature extraction, and localization as independent nodes

##### Multi-Sensor Fusion
- **LiDAR**: 3D point cloud processing with corner and planar feature extraction
- **IMU**: Gyroscope integration for improved motion modeling
- **GPS/GNSS**: Global positioning with ENU coordinate conversion
- **Wheel Odometry**: Continuous dead-reckoning integration

##### Advanced Localization
- **Particle Filter**: Robust Monte Carlo localization with configurable resampling strategies
- **Scan-to-Map Optimisation** (v3): every LiDAR scan is registered (6-DoF Gauss-Newton) against the map around the robot and corrects the particles, in SLAM and in localization; holds the heading along rows (vineyard dataset A: −28° → 0° at 250 m)
- **Keyframes, Pose Graph and Loop Closures** (v3, GTSAM optional): keyframe scans kept per topological node, loops closed by ICP with a plausibility check against neighbouring rows, and the map rebuilt at the final poses on export
- **GNSS Alignment** (v3): the pose graph estimates the map → ENU transform from the fixes (and the dual-antenna heading, if any); maps are exported in ENU
- **Localization Status** (v3): OK / WARN / ERROR for the navigation (`/vineslam/localization/status`, `current_state`) from the fit of the scan to the map, with a pose covariance from the registration
- **Topological Mapping**: Memory-efficient large-scale mapping for long-term operation
- **Feature-based Matching**: Efficient topological map queries for robust likelihood computation
- **Adaptive Updates**: Motion-triggered filter updates with configurable thresholds

##### Agricultural Environment Optimization
- **Perceptual Aliasing Handling**: Robust to repetitive vineyard corridor structures
- **Sparse Feature Management**: Efficient operation in feature-poor environments
- **Ground Plane Detection**: Specialized terrain-aware processing

#### Operation Modes

VineSLAM supports two primary modes:

1. **SLAM Mode**: Simultaneous localization and multi-layer map building for exploration and mapping tasks
2. **Localization Mode**: Real-time localization using pre-built maps for production deployment

#### Technical Highlights

- **REP-103 Compliant**: Standard ROS2 coordinate frame conventions
- **Real-time Performance**: Optimized C++17 implementation with efficient data structures
- **Comprehensive Diagnostics**: Built-in health monitoring, statistics publishing, and visualization tools

### Platform Support

- **ROS2 Humble** (primary support)
- Linux-based robotic platforms
- Compatible with standard agricultural robot hardware

---

VineSLAM v3 adds scan-to-map optimisation, keyframes, a pose graph with loop closures and GNSS alignment, and a localization mode that reports how much the navigation can trust it, on top of the modular v2.0.0 architecture. Upgrading from v2: see [Migrating from v2](#migrating-from-v2).

<div align="center">
<img align="center" width="600" height="400" src="./docs/vineslam_aosta_seq_robosense_speed.gif" alt=""> 
</div>

---

## Table of Contents
- [Version History](#version-history)
- [Migrating from v2](#migrating-from-v2)
- [Dependencies](#dependencies)
- [Installation Instructions](#installation-instructions)
- [Usage](#usage)
- [Interpreting Results](#interpreting-results)
- [Project Structure](#project-structure)
- [Contributors](#contributors)
- [Acknowledgments](#acknowledgments)
- [License](#license)

---

## Version History
Below is a list of versions released for this project. Each version has a link to its release notes or relevant documentation.

| Version                        | Release Date | Description                                                                                                                                                                                                                     |
|--------------------------------|--------------|-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| [v1.0.0](https://gitlab.inesctec.pt/agrob/prototypes/vineslam/-/tags) | 2024-11-11   | &bull; Fully compatible with ROS2 foxy <br> &bull; Sensors supported: IMU, GNSS, 3D LiDAR, 2D Odometry <br> &bull; Validation in ROSBAG2 datasets: fully tested and validated in indoor/outdoor environments <br> &bull; Deployment on robots in real time: fully tested and validated in indoor environments |
| [v2.0.0](https://gitlab.inesctec.pt/agrob/prototypes/vineslam/-/tags) | 2025-11-11   | &bull; Compatible with ROS2 Humble <br> &bull; Modular Architecture: separated ROS2 nodes for feature extractor and SLAM; <br> &bull; Enhanced Particle Filter: less features, same performance - faster PF <br> &bull; LiDAR-only estimation of Roll, Pitch, and Z with ground plane |
| [v3.0.0-rc.1](https://gitlab.inesctec.pt/agrob/prototypes/vineslam/-/tags) | 2026-11-03   | &bull; Release candidate: validated on recorded datasets, not yet on a robot (`v3.0.0` after the robot integration) <br> &bull; Scan-to-map optimisation in SLAM and localization <br> &bull; Keyframes per topological node with constant memory; pose graph with loop closures (GTSAM) <br> &bull; GNSS: map → ENU alignment in the pose graph, maps exported in ENU <br> &bull; Localization status for the navigation (OK / WARN / ERROR, pose covariance) <br> &bull; Closed parameter set: `slam.yaml` / `localization.yaml`; deterministic golden replay and benchmark scripts |


---

## Migrating from v2
Full detail in [`docs/CHANGELOG.md`](./docs/CHANGELOG.md) (3.0.0); interfaces in [`docs/interfaces.md`](./docs/interfaces.md).

- **Maps must be rebuilt with v3 SLAM.** The localization optimises against the keyframe maps the v3 SLAM exports (`nodes/keyframe_map_<n>.bin`, `keyframes.txt`); a v2 map still loads, but with a warning and without the scan-to-map optimisation.
- **Launch and parameter files**: `launch/slam.launch.py` + `config/slam.yaml` (build a map) and `launch/localization.launch.py` + `config/localization.yaml` (localize in it). Many v2 parameters are gone or are now constants: the node logs a warning for each one still given, and ignores it.
- **`current_state`** keeps its values, but `VINESLAM_ERROR` now follows the localization status (the scan no longer fits the map, no map correction while moving, no LiDAR or odometry) instead of the particle spread, which stayed at millimetres even when lost. Details in [`/vineslam/localization/status`](#is-localization-healthy).
- **Topics**: new `/vineslam/localization/status` (`diagnostic_msgs/DiagnosticStatus`); `/vineslam/localization/pose` now carries a covariance from the registration; `/vineslam/path` and `/vineslam/scan_to_map/map_released` removed; `/vineslam/features/less_flat_lego` renamed `/vineslam/features/less_flat_ground`. The RViz and debugging outputs are only built when subscribed.
- **Map folder in localization** is only read, except `vineslam_last_pose.txt` (saved every `localization.last_pose_period` while the status is OK).

---

## Dependencies

### System Libraries
- **Eigen3**: Linear algebra operations
- **Boost**: System utilities and filesystem operations
- **OpenCV**: Computer vision algorithms
- **PCL**: Point cloud processing and spatial queries

### ROS2 Packages
- **ROS2 Humble**: Base distribution with `rclcpp`, `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `visualization_msgs`, `tf2`, `tf2_ros`, `tf2_geometry_msgs`, `rosbag2_cpp`

### Optional: GTSAM (SLAM pose graph and loop closures)
- **GTSAM** (iSAM2) builds the keyframe pose graph and the loop closures of the SLAM mode
  (`mapping.pose_graph.enabled`, `loop.enabled`). Tested with GTSAM 4.3.0 built from source
  (installed in `/usr/local`, with TBB).
- Without GTSAM VineSLAM still builds (CMake prints `vineslam_backend: GTSAM not found`): the
  localization-only mode is unaffected, and SLAM runs without pose graph or loop closures (set
  `mapping.pose_graph.enabled: false`). Robots that only localize can build without it
  (`-DVINESLAM_WITH_GTSAM=OFF`).

### Installation
```bash
# System dependencies
sudo apt-get update && sudo apt-get install -y \
  libopencv-dev \
  libboost-dev \
  libeigen3-dev \
  libpcl-dev \
  ros-humble-desktop

# Additional ROS2 packages
sudo apt-get install -y \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-rosbag2-cpp

# Or, from the workspace root, let rosdep install what the package.xml files declare
rosdep install --from-paths src --ignore-src -r -y
```

GTSAM (optional, for SLAM; see above), built from source:
```bash
sudo apt-get install -y libtbb-dev cmake build-essential
git clone https://github.com/borglab/gtsam.git && cd gtsam
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release \
  -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
  -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF
make -j$(nproc) && sudo make install && sudo ldconfig
```

### Supported Sensors
- **LiDAR**: 3D point cloud sensors (e.g., RSLidar)
- **IMU**: UM7 or compatible units
- **GPS/GNSS**: Standard NavSatFix receivers
- **Wheel Encoders**: Standard odometry messages

---

## Installation Instructions

Follow these steps to set up the project in your local environment.

1. **Clone the repository**:
    ```bash
    cd <path_to_ros2_ws>/src
    git clone https://gitlab.inesctec.pt/agrob/prototypes/vineslam -b master
    ```
2. **Install the dependencies** (see [Dependencies](#dependencies); GTSAM only for the SLAM pose graph and loop closures).
3. **Compile VineSLAM**:
    ```bash
    cd <path_to_ros2_ws>
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
    source install/setup.bash
    ```
   The `vineslam_core` build output says whether GTSAM was found (`vineslam_backend: GTSAM <version> found`).
   Optionally run the unit tests: `colcon test --packages-select vineslam_core && colcon test-result --verbose`.
   

---

## Usage

Before running VineSLAM, review the [Interfaces](./docs/interfaces.md) documentation for:
- Published/subscribed topics
- Transform frames (tf)
- Available parameters and their meanings

Configure your setup by:
1. **Remapping topics** to match your sensor topics
2. **Tuning parameters** for your robot and environment
3. **Setting map datum** for GPS integration (if used)

### SLAM: build a map
```bash
ros2 launch vineslam_ros slam.launch.py
```
Before the first run, adapt to your robot:
- **Parameters**: [`vineslam_ros/config/slam.yaml`](./vineslam_ros/config/slam.yaml) holds every parameter
  you normally adjust (frames, LiDAR type, robot box, motion model, IMU, GNSS datum, map size,
  keyframes, scan-to-map, pose graph, loop closures), with comments.
- **Topics and map folder**: the remappings (your LiDAR, IMU, odometry and GNSS topics) and the output
  map folder (default `~/vineslam_maps/map/`) are at the top of
  [`vineslam_ros/launch/slam.launch.py`](./vineslam_ros/launch/slam.launch.py).
- **TF**: the LiDAR and IMU mounting are read from TF (`base_frame_id` -> `lidar_frame_id` / `imu_frame_id`).

The map is written to the map folder when the launch is stopped (Ctrl-C; writing it can take up to a
couple of minutes on large maps). `output_map/map_keyframes.ply` is the keyframe point cloud map (for
viewing); `nodes/keyframe_map_<n>.bin` hold the same clouds per topological node, for the scan-to-map
optimisation in localization, and `keyframes.txt` the final keyframe poses.
RViz: `rviz2 -d $(ros2 pkg prefix vineslam_ros)/share/vineslam_ros/config/vineslam.rviz`.

### Localization only: localize in a map built before
```bash
ros2 launch vineslam_ros localization.launch.py
```
Parameters in [`vineslam_ros/config/localization.yaml`](./vineslam_ros/config/localization.yaml) (same frames,
sensors and LiDAR settings as the map was built with, plus the initial pose,
`localization.initialization_type`: 0 interactive marker in RViz, 1 last pose of the previous run
(saved every `localization.last_pose_period` while the status is OK), 2 fixed pose from a file in the
map folder; 1 and 2 fall back to the marker if the file is missing); remappings and map folder in
[`vineslam_ros/launch/localization.launch.py`](./vineslam_ros/launch/localization.launch.py).

### Running on recorded bags
`vineslam_ros/launch/rosbags/` has one launch file per dataset used to develop and validate VineSLAM.
Each one layers its own parameters (`vineslam_ros/config/rosbags/<bag>.yaml`) on top of `slam.yaml`,
remaps the bag's topics, publishes the static transforms the bag lacks, plays the bag with `--clock`
and opens RViz:
```bash
ros2 launch vineslam_ros the dataset set-up        # greenhouse, VLP-16 + IMU, no GNSS
ros2 launch vineslam_ros the vineyard dataset A set-up   # vineyard, VLP-16 + IMU + GNSS
ros2 launch vineslam_ros the vineyard dataset B set-up         # vineyard, Robosense 32, no IMU, RTK GNSS
ros2 launch vineslam_ros the dataset set-up          # indoor/outdoor, Robosense 32, no IMU, no GNSS
```
Common arguments: `bag:=<path>`, `rate:=2.0`, `map_folder:=<folder>`, `rviz:=false`,
`play:=false` (play the bag yourself), `experiment:=<a.yaml>,...` (overrides from
[`config/rosbags/experiments/`](./vineslam_ros/config/rosbags/experiments/README.md)) and
`localize_in:=<map folder>` (localization only in a map built before, from the pose in its
`vineslam_fixed_pose.txt`, instead of SLAM). They are also good
examples of the parameters, topics and transforms a new robot needs.

### Standalone nodes
```bash
ros2 run vineslam_ros vineslam_feature_extractor_node
ros2 run vineslam_ros vineslam_localization_node

# Standalone LiDAR (ICP) odometry - independent of the localization node
ros2 launch vineslam_ros run_lidar_odometry.launch.py
```

VineSLAM provides three nodes total — see [`docs/interfaces.md`](./docs/interfaces.md) for the full topic/parameter reference of each:
- `vineslam_feature_extractor_node` — extracts corner/planar/ground features from raw LiDAR
- `vineslam_localization_node` — particle filter localization + topological mapping
- `vineslam_lidar_odometry_node` — ICP-based scan-to-scan LiDAR odometry (standalone)


---

## Interpreting Results

### Is localization healthy?
`vineslam_localization_node` publishes `/vineslam/localization/current_state` (`std_msgs/String`) on every update, one of:

| Value | Meaning |
|-------|---------|
| `VINESLAM_INITIALIZING` | Particle filter not yet initialized (waiting for the configured `localization.initialization_type`) |
| `VINESLAM_OK` | Status OK or WARN (see below) |
| `VINESLAM_ERROR` | Status ERROR, or no odometry for `status.stale_timeout` — treat the current pose estimate as unreliable |

The level comes from `/vineslam/localization/status` (`diagnostic_msgs/DiagnosticStatus`, published at every update, with the reason in `message` and the values behind it in `values`):

| Level | When (defaults in `config/localization.yaml`, `status.*`) |
|-------|------|
| ERROR | the scan no longer fits the map (registration residual above 0.15 m, median over 2 s), no applied map correction during 5 s of motion, no LiDAR update for 1 s, no odometry for 1 s |
| WARN | residual above 0.12 m, little map around the robot (less than 20 % of the scan's surfaces matched, median over 5 s), no correction during 2 s of motion, not yet registered against the map |
| OK | none of these |

A level stays until its conditions have been clear for 5 s. The particle spread is not used: the scan-to-map corrections move the particles rigidly, so it stays at millimetres even when the robot is lost. On vineyard dataset A (afternoon run localized in the morning map, lost from 633 s in rows the map barely covers) ERROR from 632 s, WARN from 577 s as the map thinned out, no ERROR while the localization was good. The thresholds come from same-day data: revalidate them on other sites and seasons. The pose covariance (`/vineslam/localization/pose`) follows the same logic: the covariance of the last applied registration with floors (`status.min_sigma_*`), growing with the distance since that correction (`status.drift_*`), at least `status.error_sigma_*` while ERROR.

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

**`/vineslam/mapping/stats`** (localization node, only when `mapping.enable_mapping: true`, published every 5s):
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
`avg_rms_error` is the ICP registration residual — a sudden jump usually means a bad frame-to-frame match (fast motion, feature-poor scan, or a wrong initial guess).

### RViz2
See the displays listed under [Usage](#usage) — a spread-out or bimodal `/vineslam/localization/particles` cloud is an unresolved initialization ambiguity (the optimiser then waits for a unimodal filter: no corrections, WARN then ERROR).

---

## Project Structure
| Folder/File       | Description                                                                                                                           |
|-------------------|---------------------------------------------------------------------------------------------------------------------------------------|
| `/docs`           | ROS2 interfaces (`interfaces.md`), `CHANGELOG.md`, the v3 architecture proposal (`architecture/`), the dataset benchmarks (`benchmark/`) and the images of this README |
| `/public`         | Contains the auto-generated Doxygen documentation (published to GitLab Pages)                                                         |
| `/vineslam`       | Implements a ROS2 metapackage for vineslam                                                                                          |
| `/vineslam_core`  | Core VineSLAM algorithms and mathematical implementations (pure C++, no ROS dependencies)                                             |
| `/vineslam_ros`   | Implements all the VineSLAM ROS2 interfaces (publishers, subscribers, services)                                                       |
| `/vineslam_ros/launch`, `/vineslam_ros/config` | `slam` and `localization` launch files and parameter files for your robot; `rosbags/` holds the set-ups of the validation datasets |
| `/scripts`        | Documentation extraction and benchmark scripts (`scripts/benchmark/`: runs on the datasets, evaluation, deterministic golden replay) |
| `Doxyfile`        | Configuration file for generating code documentation with Doxygen                                                                     |

---

## Contributors
We thank the following team members for their contributions to this project:

| Name                    | Email                                                           |
|-------------------------|-----------------------------------------------------------------|
| **André Silva Aguiar**  | [andre.s.aguiar@inesctec.pt](mailto:andre.s.aguiar@inesctec.pt) |
| Filipe Neves dos Santos | [fbsantos@inesctec.pt](mailto:fbsantos@inesctec.pt)             |

---

## Acknowledgments
This prototype was funded and developed under the following projects:

- [SCORPION](https://scorpion-h2020.eu/) - SCORPION’s objective is to develop a safe and autonomous precision spraying tool integrated into a modular unmanned tractor (robotics platform) to increase spraying efficiency, while reducing human and animal exposure to pesticides, water usage and labour costs.
- [ROMOVI](https://www.inesctec.pt/en/projects/romovi#about) - The RoMoVi project main objective is the development of robotic components and a modular and extensible mobile platform, which will allow in the future to provide commercial solutions for hillside vineyards capable of autonomously executing operations of monitoring and logistics.
- [ROSIN](https://www.rosin-project.eu/) - ROS-Industrial aims to transfer value and the ease of application to industrial hardware, by developing new components, improving existing ones, but also by performing non-development work such as compiling usage and development guidelines or performing license audits.

<div align="center">
    <p align="center">
      <img src="https://scorpion-h2020.eu/wp-content/uploads/2023/03/logo-scorpion-simple.png" width="150" style="margin-right: 50px;"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; <!-- Espaço entre as imagens -->
      <img src="http://rosin-project.eu/wp-content/uploads/rosin_ack_logo_wide.png" width="150" style="margin-right: 50px;"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; <!-- Espaço entre as imagens -->
      <img src="https://www.advid.pt/uploads/PROJETOS/projetos-logos/L7-P1-ROMOVI-Logo_01.png" width="150" style="margin-right: 50px;"/>
    </p>
</div>

<div align="center">
    <p align="center">
      <img src="https://repositorio.inesctec.pt/logos/compete.png" width="150" style="margin-right: 50px;"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; <!-- Espaço entre as imagens -->
      <img src="https://repositorio.inesctec.pt/logos/norte2020/portugal2020.svg" width="150" style="margin-right: 50px;"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; <!-- Espaço entre as imagens -->
      <img src="https://repositorio.inesctec.pt/logos/ue-feder_cor.jpg" width="150" style="margin-right: 50px;"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; <!-- Espaço entre as imagens -->
      <img src="https://repositorio.inesctec.pt/logos/logo_cores.jpg" width="150" style="margin-right: 50px;"/>
    </p>
</div>

---

## License
This project is licensed under the **GNU General Public License v3.0** - see the [LICENSE](LICENSE) file for details.

---
