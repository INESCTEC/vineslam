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

**VineSLAM** is a particle filter-based localization and mapping system specifically designed for challenging outdoor agricultural environments such as vineyard corridors, orchards, and field robotics applications. Built on ROS2 Humble, VineSLAM combines advanced LiDAR feature extraction with multi-sensor fusion to deliver robust 6-DOF pose estimation in perceptually challenging scenarios.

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

VineSLAM v2.0.0 represents a complete architectural redesign focused on modularity, maintainability, and real-world robustness for agricultural robotics applications.

<div align="center">
<img align="center" width="600" height="400" src="./docs/vineslam_aosta_seq_robosense_speed.gif" alt=""> 
</div>

---

## Table of Contents
- [Version History](#version-history)
- [Software Roadmap](#software-roadmap)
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


---

## Software Roadmap
The planned milestones and tasks for the project's development. Completed tasks are marked.

- [x] **ROS2 Compatibility**
    - [x] Compatible with ROS2 foxy
    - [x] Compatible with ROS2 humble
- [x] **Fully working on indoor/outdoor 3D urban environmets**
    - [x] Precise mapping in indoor/outdoor 3D urban environments
    - [x] Precise 3D localization on the robot in real-time in indoor/outdoor 3D urban environments - **extensive testing**
- [ ] **Fully working on outdoor 3D complex agricultural environments**
    - [x] Precise mapping in outdoor 3D complex agricultural environments
    - [x] Short-term tests (<500m) on the robot in real-time in outdoor 3D complex agricultural environments
    - [ ] Long-term tests (>500m) on the robot in real-time in outdoor 3D complex agricultural environments
- [ ] **Particle Filter (PF) improvement**
    - [x] Correct model state to support **pure rotations** misaligned with robot's centre of mass
    - [X] Improve PF performance on harsh inclinations (roll and pitch)
- [ ] **Semantic Data**
    - [ ] Create mapping process for semantic data in agriculture: trunks, fruits, leaves, and others
    - [ ] Create filtering process for dynamic data: persons, animals, cars, and others
    - [ ] Use semantic mapping process in the localization loop
- [ ] **Integrate Loop Closure**
    - [ ] Explore open-source Loop Closure frameworks
    - [ ] Integrate Loop Closure on VineSLAM using the Topological Map concept
    - [ ] Validate improvements of the mapping process with this implementation

#### User Stories 

-  As a developer, I want to improve VineSLAM precision using only the LiDAR, so that I can have a more robust algorithm
-  As a user, I want to have all VineSLAM code documented with a Doxygen webpage, so that I can better understand VineSLAM's implementation
-  As a developer, I want to implement a LiDAR-Inertial-Only VineSLAM version with prediction based on LiDAR-Odometry, so that I have a SLAM version for handheld systems
-  As a researcher, I want to implement and test a Loop-Closure approach on VineSLAM, so that I can correct drift in long-term sequences
-  As a user, I want to have a clear and updated README file, so that I can understand VineSLAM and know how to use it
-  As a researcher, I want to add a Semantic Mapping Layer to VineSLAM, so that I can take advantage of agricultural objects (trunks, fruits, leaves) for localization and mapping

---

## Dependencies

### System Libraries
- **Eigen3**: Linear algebra operations
- **Boost**: System utilities and filesystem operations
- **OpenCV**: Computer vision algorithms
- **PCL**: Point cloud processing and spatial queries

### ROS2 Packages
- **ROS2 Humble**: Base distribution with `rclcpp`, `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `visualization_msgs`, `tf2`, `tf2_ros`, `tf2_geometry_msgs`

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
  ros-humble-tf2-geometry-msgs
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
2. **Compile VineSLAM**:
    ```bash
    cd <path_to_ros2_ws>
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
    ```
   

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

### Quick Start
```bash
# Launch feature extraction and localization
# (note: this does NOT include the standalone LiDAR odometry node below)
ros2 launch vineslam_ros run_vineslam.launch.py

# Or launch individual nodes
ros2 run vineslam_ros vineslam_feature_extractor_node
ros2 run vineslam_ros vineslam_localization_node

# Standalone LiDAR (ICP) odometry - independent of the localization node
ros2 launch vineslam_ros run_lidar_odometry.launch.py
```

VineSLAM provides three nodes total — see [`docs/interfaces.md`](./docs/interfaces.md) for the full topic/parameter reference of each:
- `vineslam_feature_extractor_node` — extracts corner/planar/ground features from raw LiDAR
- `vineslam_localization_node` — particle filter localization + topological mapping
- `vineslam_lidar_odometry_node` — ICP-based scan-to-scan LiDAR odometry (standalone)

See [example launch files](./vineslam_ros/launch/) for complete configuration examples.

---

## Interpreting Results

### Is localization healthy?
`vineslam_localization_node` publishes `/vineslam/localization/current_state` (`std_msgs/String`) on every update, one of:

| Value | Meaning |
|-------|---------|
| `VINESLAM_INITIALIZING` | Particle filter not yet initialized (waiting for the configured `localization.initialization_type`) |
| `VINESLAM_OK` | Pose uncertainty is within bounds |
| `VINESLAM_ERROR` | Pose uncertainty exceeds the bounds below — treat the current pose estimate as unreliable |

`VINESLAM_ERROR` is triggered when the particle filter's estimated position uncertainty exceeds **0.5 m** (any of x/y/z) or its yaw uncertainty exceeds **20°**. These thresholds are currently hardcoded in `vineslam_localization.h` (`max_pose_uncertainty_xyz_`, `max_pose_uncertainty_yaw_`) — not exposed as ROS parameters, so they cannot be tuned per deployment without recompiling.

### Statistics topics (JSON)
All `*/stats` topics are `std_msgs/String` carrying a flat JSON object, published on every processing cycle unless noted:

**`/vineslam/features/stats`** (feature extractor):
```json
{"corners": 120, "planars": 340, "planars_less_flat": 210, "ground_points": 5200}
```
Counts of features extracted from the current LiDAR scan. A sustained drop toward 0 usually means the LiDAR input stopped or the environment is too feature-poor for the current thresholds.

**`/vineslam/localization/stats`** (localization node):
```json
{"processed_updates": 42, "successful_updates": 40, "success_rate": 0.952,
 "last_processing_time_ms": 18.3,
 "pose_uncertainty": {"x": 0.05, "y": 0.04, "yaw": 0.01},
 "weight_stats": {"min": 0.001, "max": 0.02, "variance": 0.0003}}
```
`pose_uncertainty` is what drives `current_state` above. A low, non-collapsing `weight_stats.variance` alongside a growing `pose_uncertainty` is a sign of particle deprivation / divergence.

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
See the displays listed under [Usage](#usage) — `/vineslam/localization/particles` collapsing to a tight cluster is the visual counterpart of low `pose_uncertainty`; a spread-out or bimodal cloud corresponds to `VINESLAM_ERROR` or an unresolved initialization ambiguity.

---

## Project Structure
| Folder/File       | Description                                                                                                                           |
|-------------------|---------------------------------------------------------------------------------------------------------------------------------------|
| `/docs`           | Contains the images used in this README file and the ROS2 interfaces used by VineSLAM                                                 |
| `/public`         | Contains the auto-generated Doxygen documentation (published to GitLab Pages)                                                         |
| `/vineslam`       | Implements a ROS2 metapackage for vineslam                                                                                          |
| `/vineslam_core`  | Core VineSLAM algorithms and mathematical implementations (pure C++, no ROS dependencies)                                             |
| `/vineslam_ros`   | Implements all the VineSLAM ROS2 interfaces (publishers, subscribers, services)                                                       |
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
      <img src="https://scorpion-h2020.eu/wp-content/uploads/2021/03/logo-scorpion-simple.png" width="150" style="margin-right: 50px;"/>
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
