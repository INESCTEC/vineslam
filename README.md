<div align="center">
  <p align="center">
    <img src="./docs/INESCTEC_MAIN.png" alt="INESC TEC" width="200"/>
    &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
    <img src="./docs/TRIBE_MAIN.png" alt="TRIBE" width="200"/>
  </p>

# VineSLAM

**LiDAR localization and mapping for agricultural robots.**<br>
Vineyards, orchards and other row crops, on ROS 2.

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)](#install)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)
[![Version](https://img.shields.io/github/v/tag/INESCTEC/vineslam?label=version)](https://github.com/INESCTEC/vineslam/releases)

<img src="./docs/images/citrusfarm_06_map.png" width="720" alt="VineSLAM map of a citrus orchard (CitrusFarm dataset, sequence 06), coloured by height, with the robot trajectory in red"/>

<sub>A citrus orchard mapped by VineSLAM (public <a href="https://ucr-robotics.github.io/Citrus-Farm-Dataset/">CitrusFarm</a> dataset), with the robot's path in red.</sub>
</div>

## Why VineSLAM

Long rows that all look the same, canopy that moves and changes with the seasons, uneven ground, and
no walls to lock onto: fields are hard for SLAM. VineSLAM is built for them.

- 🌱 **Made for rows**: features and scan-to-map registration that hold the heading along long, repetitive rows.
- 🗺️ **Map once, localize every day**: SLAM with loop closures to build the map, then a light localization mode for daily operation.
- 🛰️ **Your sensors**: 3D LiDAR (Velodyne, Robosense, Ouster) and wheel odometry; IMU and GNSS optional.
- 🚦 **Knows when it's lost**: an OK / WARN / ERROR status and a pose covariance for the navigation.
- ⚡ **Light**: ~4 ms per scan on a laptop CPU, no GPU.

## Benchmarks

Measured on public datasets with [open scripts](./benchmarks/README.md), so anyone can reproduce them.
GNSS is not used by VineSLAM in these runs: the RTK ground truth is an independent reference.

| Dataset | Sequence | Length | Position error (ATE RMSE) | Drift per 50 m |
|---|---|---|---|---|
| [CitrusFarm](https://ucr-robotics.github.io/Citrus-Farm-Dataset/) (citrus orchard) | 06 | 357 m | 0.40 m | 0.8 % |

<p align="center">
  <img src="./docs/images/citrusfarm_06_trajectory.png" width="820" alt="CitrusFarm 06: VineSLAM trajectory against the RTK ground truth, and the position error over time"/>
</p>

More sequences and datasets are on the way. Method, metrics and how to add a dataset:
[`benchmarks/README.md`](./benchmarks/README.md).

## Install

ROS 2 Humble on Ubuntu 22.04:

```bash
cd <ros2_ws>/src
git clone https://github.com/INESCTEC/vineslam
cd <ros2_ws>
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

<details>
<summary><b>Optional: GTSAM, for the pose graph and loop closures in SLAM</b></summary>

```bash
sudo apt-get install -y libtbb-dev cmake build-essential
git clone https://github.com/borglab/gtsam.git && cd gtsam && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release \
  -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF
make -j$(nproc) && sudo make install && sudo ldconfig
```

Tested with GTSAM 4.3.0. Without it VineSLAM still builds: localization is unaffected, and SLAM runs
without pose graph or loop closures (`mapping.pose_graph.enabled: false`).
</details>

## Run

```bash
ros2 launch vineslam_ros slam.launch.py           # build a map (saved when you stop it with Ctrl-C)
ros2 launch vineslam_ros localization.launch.py   # localize in that map
```

**Try it on real data first:** the [benchmark](./benchmarks/README.md) downloads a public sequence and
runs it with RViz (`benchmarks/run.py citrusfarm 06_14B_Jackal --rviz`).

**On your robot**, set:
- the parameters in [`slam.yaml`](./vineslam_ros/config/slam.yaml) / [`localization.yaml`](./vineslam_ros/config/localization.yaml) (frames, LiDAR type, robot size; all commented);
- your sensor topics and the map folder at the top of [`slam.launch.py`](./vineslam_ros/launch/slam.launch.py) / [`localization.launch.py`](./vineslam_ros/launch/localization.launch.py);
- the LiDAR and IMU mounting in TF.

The [benchmark's CitrusFarm set-up](./benchmarks/datasets/citrusfarm) is a complete example of what a new robot needs.

## Documentation

| | |
|---|---|
| [Interfaces](./docs/interfaces.md) | every node, topic, frame and parameter |
| [Monitoring the localization](./docs/monitoring.md) | status levels, statistics topics, what to look at when it fails |
| [Benchmarks](./benchmarks/README.md) | datasets, metrics, running your own evaluation |
| [Changelog](./docs/CHANGELOG.md) · [Migrating from v2](./docs/migrating_from_v2.md) | what changed in each version |

## Contributing

Issues and pull requests are welcome. For code: follow [`.clang-format`](./.clang-format), add unit
tests in `vineslam_core/test/`, and for changes to localization or mapping include a
[benchmark](./benchmarks/README.md) before and after.

## Acknowledgments

Developed at [INESC TEC](https://www.inesctec.pt) by **André Silva Aguiar**
([andre.s.aguiar@inesctec.pt](mailto:andre.s.aguiar@inesctec.pt)) and Filipe Neves dos Santos
([fbsantos@inesctec.pt](mailto:fbsantos@inesctec.pt)), with funding from the
[SCORPION](https://scorpion-h2020.eu/), [ROMOVI](https://www.inesctec.pt/en/projects/romovi#about) and
[ROSIN](https://www.rosin-project.eu/) projects.

<p align="center">
  <img src="https://scorpion-h2020.eu/wp-content/uploads/2023/03/logo-scorpion-simple.png" height="40"/>&nbsp;&nbsp;&nbsp;
  <img src="http://rosin-project.eu/wp-content/uploads/rosin_ack_logo_wide.png" height="40"/>&nbsp;&nbsp;&nbsp;
  <img src="https://www.advid.pt/uploads/PROJETOS/projetos-logos/L7-P1-ROMOVI-Logo_01.png" height="40"/>&nbsp;&nbsp;&nbsp;
  <img src="https://repositorio.inesctec.pt/logos/compete.png" height="40"/>&nbsp;&nbsp;&nbsp;
  <img src="https://repositorio.inesctec.pt/logos/norte2020/portugal2020.svg" height="40"/>&nbsp;&nbsp;&nbsp;
  <img src="https://repositorio.inesctec.pt/logos/ue-feder_cor.jpg" height="40"/>
</p>

## License

[GPL v3](LICENSE). A commercial license is available from INESC TEC for industrial projects that do not wish to use the GPL.
