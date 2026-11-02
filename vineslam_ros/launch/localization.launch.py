#!/usr/bin/env python3
"""VineSLAM localization only: feature extractor + localization in a map built before with SLAM.

    ros2 launch vineslam_ros localization.launch.py

Edit the parameters in config/localization.yaml, the remappings below (your sensor topics) and the
map folder (the one slam.launch.py wrote). The LiDAR (and IMU) mounting comes from TF
(base_frame_id -> lidar_frame_id / imu_frame_id).
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = os.path.join(FindPackageShare('vineslam_ros').find('vineslam_ros'), 'config', 'localization.yaml')
    map_folder = os.path.expanduser('~/vineslam_maps/map/')  # map to localize in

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

    # VineSLAM localization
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
        ]
    )

    return LaunchDescription([
        feature_extractor_node,
        localization_node
    ])
