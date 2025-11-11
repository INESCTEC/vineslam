# VineSLAM - ROS2 Interfaces

## Architecture Overview

VineSLAM v2.0.0 features a modular architecture with three main nodes:

- **`vineslam_feature_extractor_node`**: Processes raw LiDAR data and extracts features
- **`vineslam_localization_node`**: Performs particle filter localization using multi-sensor fusion

---

## ROS2 Nodes

### `vineslam_feature_extractor_node`

Processes raw LiDAR point clouds and extracts geometric features.

#### Subscribed Topics
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/lidar_points` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Raw LiDAR point cloud |

#### Published Topics
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/vineslam/features/corners` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Sharp corner features |
| `/vineslam/features/planars` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Flat planar features |
| `/vineslam/features/planars_less_flat` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Less flat planar features |
| `/vineslam/features/ground_plane` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Ground plane points |
| `/vineslam/features/stats` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | Feature extraction statistics |

#### Transform Frames
- **Listens**: `base_link` → `lidar_frame_id`

#### Parameters
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `lidar_type` | string | `"Velodyne"` | LiDAR sensor type. Supported (`"Velodyne`, `"Robosense"`, `"Ouster"`) |
| `world_frame_id` | string | `"map"` | World/map frame ID |
| `base_frame_id` | string | `"base_link"` | Robot base frame ID |
| `lidar_frame_id` | string | `"velodyne"` | LiDAR sensor frame ID |
| `robot_dimensions.x` | double | `1.0` | Robot dimension in x (meters) |
| `robot_dimensions.y` | double | `1.0` | Robot dimension in y (meters) |
| `robot_dimensions.z` | double | `1.0` | Robot dimension in z (meters) |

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

**Mapping Outputs:**
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/vineslam/mapping/corners` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Global corner feature map |
| `/vineslam/mapping/planars` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Global planar feature map |
| `/vineslam/mapping/ground` | [sensor_msgs/PointCloud2](https://docs.ros2.org/humble/api/sensor_msgs/msg/PointCloud2.html) | Global ground plane map |
| `/vineslam/mapping/topological` | [visualization_msgs/MarkerArray](https://docs.ros2.org/humble/api/visualization_msgs/msg/MarkerArray.html) | Topological map visualization |
| `/vineslam/mapping/stats` | [std_msgs/String](https://docs.ros2.org/humble/api/std_msgs/msg/String.html) | Mapping statistics (published every 5s) |

**Debug Outputs:**
| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/vineslam/input/gps` | [geometry_msgs/PoseStamped](https://docs.ros2.org/humble/api/geometry_msgs/msg/PoseStamped.html) | GPS measurements in map frame |
| `/vineslam/input/odom` | [nav_msgs/Odometry](https://docs.ros2.org/humble/api/nav_msgs/msg/Odometry.html) | Processed odometry data |

#### Transform Frames
- **Broadcasts**: `base_frame_id` → `world_frame_id` (map)
- **Listens**: `odom` → `base_frame_id`, `base_frame_id` → `imu_frame_id`, `base_frame_id` → `gps_frame_id`

---

## Parameters Reference

### Frame Configuration
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `world_frame_id` | string | `"map"` | Map/world reference frame |
| `base_frame_id` | string | `"base_link"` | Robot base reference frame |
| `imu_frame_id` | string | `"imu_link"` | IMU sensor frame |
| `gps_frame_id` | string | `"gps_link"` | GPS sensor frame |

### Particle Filter
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `num_particles` | int | `300` | Number of particles |
| `min_translation_update` | double | `0.01` | Minimum translation for filter update (m) |
| `min_rotation_update` | double | `0.001` | Minimum rotation for filter update (rad) |

### Motion Model
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `motion_model.sigma_xx` | double | `0.4` | Translation noise in x (m) |
| `motion_model.sigma_yy` | double | `0.4` | Translation noise in y (m) |
| `motion_model.sigma_zz` | double | `0.1` | Translation noise in z (m) |
| `motion_model.sigma_yaw_yaw` | double | `2.0` | Yaw rotation noise (deg) |
| `motion_model.sigma_yaw_trans` | double | `0.5` | Translation-induced yaw noise |
| `motion_model.sigma_roll` | double | `0.01` | Roll noise (deg) |
| `motion_model.sigma_pitch` | double | `0.1` | Pitch noise (deg) |

### GNSS Configuration
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `gnss.datum_latitude` | double | `0.0` | Map origin latitude (decimal degrees) |
| `gnss.datum_longitude` | double | `0.0` | Map origin longitude (decimal degrees) |
| `gnss.datum_altitude` | double | `0.0` | Map origin altitude (meters) |
| `gnss.heading_offset` | double | `0.0` | GPS heading offset (degrees) |
| `gnss.use_gnss` | bool | `false` | Enable GPS position measurements |
| `gnss.use_heading` | bool | `false` | Enable GPS heading measurements |

### IMU Configuration
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `imu.use_gyro` | bool | `false` | Enable gyroscope integration in motion model |
| `imu.use_imu` | bool | `false` | Enable IMU orientation measurements |

### LiDAR Configuration
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `lidar.use_lidar` | bool | `true` | Enable LiDAR feature measurements |

### Localization
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `localization.initialization_type` | int | `0` | Initialization: `0` → interactive marker initialization, `1` → initialization with last pose estimated during last execution, `2` → initialization with fixed pose stored in a file |

### Mapping
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `mapping.enable_mapping` | bool | `true` | Enable **map building**, or perform **Localization-only** with previously built map |
| `topological_map.folder` | string | `"./maps/"` | Directory for map storage |
| `topological_map.dimensions.x` | double | `100.0` | Map size in x (meters) |
| `topological_map.dimensions.y` | double | `100.0` | Map size in y (meters) |
| `topological_map.dimensions.square_size` | double | `10.0` | Topological node size (meters) |
| `grid_map.origin.z` | double | `-0.5` | Grid map origin z-coordinate |
| `grid_map.height` | double | `25.0` | Grid map height (meters) |
| `grid_map.resolution` | double | `0.25` | Grid map resolution (meters) |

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
# Launch complete system
ros2 launch vineslam_ros run_vineslam.launch.py

# Or launch individual nodes
ros2 run vineslam_ros vineslam_feature_extractor_node
ros2 run vineslam_ros vineslam_localization_node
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
