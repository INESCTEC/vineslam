#!/usr/bin/env python3
"""VineSLAM SLAM: feature extractor + localization/mapping, building a new map.

    ros2 launch vineslam_ros slam.launch.py

Edit the parameters in config/slam.yaml, the remappings below (your sensor topics) and the map
folder. The LiDAR (and IMU) mounting comes from TF (base_frame_id -> lidar_frame_id / imu_frame_id).
The map is written to the map folder when the launch is stopped (Ctrl-C).
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = os.path.join(FindPackageShare('vineslam_ros').find('vineslam_ros'), 'config', 'slam.yaml')
    map_folder = os.path.expanduser('~/vineslam_maps/map/')  # output map

    # VineSLAM feature extractor
    feature_extractor_node = Node(
        package='vineslam_ros',
        executable='vineslam_feature_extractor_node',
        name='vineslam_feature_extractor',
        output='screen',
        parameters=[config],
        remappings=[
            ('lidar_points', '/velodyne_points'),
            ('imu/data', '/imu/data'),
            ('odom', '/odom'),
        ]
    )

    # VineSLAM localization and mapping
    localization_node = Node(
        package='vineslam_ros',
        executable='vineslam_localization_node',
        name='vineslam_localization',
        output='screen',
        parameters=[
            config,
            {
                'topological_map.folder': map_folder,
            }
        ],
        remappings=[
            ('imu/data', '/imu/data'),
            ('odom', '/odom'),
            ('gps/fix', '/gps/fix'),
            ('gps/heading', '/gps/heading'),
        ],
        # Writing the map at shutdown takes longer than the default 5 s
        sigterm_timeout='120',
        sigkill_timeout='120',
    )

    return LaunchDescription([
        feature_extractor_node,
        localization_node
    ])
