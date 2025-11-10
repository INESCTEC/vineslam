#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # VineSLAM Mapping Node (standalone)
    mapping_node = Node(
        package='vineslam_ros',
        executable='vineslam_feature_extractor_node',
        name='vineslam_feature_extractor',
        output='screen',
        parameters=[
            {
                'lidar_type': 'Velodyne',
                'world_frame_id': 'map_nn2',
                'base_frame_id': 'base_link',
                'lidar_frame_id': 'velodyne',
                'robot_dimensions.x': 1.0,
                'robot_dimensions.y': 1.0,
                'robot_dimensions.z': 1.0,
            }
        ],
        remappings=[
            ('lidar_points', '/velodyne_points'),
            #('lidar_points', '/robot/velodyne_points'),
        ]
    )

    return LaunchDescription([
        mapping_node
    ])
