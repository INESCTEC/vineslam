#!/usr/bin/env python3
"""VineSLAM localization only: feature extractor + localization in a map built before with SLAM.

    ros2 launch vineslam_ros localization.launch.py

Edit the parameters in config/localization.yaml, the remappings below (your sensor topics) and the
map folder (the one slam.launch.py wrote). The LiDAR (and IMU) mounting comes from TF
(base_frame_id -> lidar_frame_id / imu_frame_id).

    monitor:=true  also starts vineslam_monitor_node (config/monitor.yaml): CPU / RAM, sensor rates and
                   localization health in rotated files, for diagnosing problems afterwards
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('vineslam_ros').find('vineslam_ros')
    config = os.path.join(share, 'config', 'localization.yaml')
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

    # VineSLAM monitor (optional): rates counted on the same sensor topics
    monitor_node = Node(
        package='vineslam_ros',
        executable='vineslam_monitor_node',
        name='vineslam_monitor',
        output='screen',
        parameters=[os.path.join(share, 'config', 'monitor.yaml')],
        remappings=[
            ('lidar_points', '/velodyne_points'),
            ('imu/data', '/imu/data'),
            ('odom', '/odom'),
        ],
        condition=IfCondition(LaunchConfiguration('monitor')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('monitor', default_value='false', description='true: also run vineslam_monitor_node'),
        feature_extractor_node,
        localization_node,
        monitor_node,
    ])
