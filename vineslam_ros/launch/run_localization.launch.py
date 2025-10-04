#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # VineSLAM Localization Node
    localization_node = Node(
        package='vineslam_ros',
        executable='vineslam_localization_node',
        name='vineslam_localization',
        output='screen',
        parameters=[
            {
                # Frame IDs
                'map_frame_id': 'map_nn2',
                'base_frame_id': 'base_footprint',
                'imu_frame_id': 'imu_link',
                'gps_frame_id': 'gps_link',
                
                # Particle Filter Configuration
                'num_particles': 300,
                'min_translation_update': 0.2,
                'min_rotation_update': 0.05,
                
                # Motion Model Parameters
                'motion_model.sigma_xx': 2.0,
                'motion_model.sigma_yy': 1.0,
                'motion_model.sigma_zz': 0.7,
                'motion_model.sigma_xy': 0.3,
                'motion_model.sigma_yaw_yaw': 1.5,
                'motion_model.sigma_yaw_trans': 1.2,
                'motion_model.sigma_roll': 0.01,
                'motion_model.sigma_pitch': 0.01,

                # GNSS Configuration
                'gnss.datum_latitude': 41.166355599999996,
                'gnss.datum_longitude': -7.5550602,
                'gnss.datum_altitude': 233.504,
                'gnss.heading_offset': 270.0,
                'gnss.use_gnss': True,
                'gnss.use_heading': True,
                
                # IMU Configuration
                'imu.use_imu': False,
            }
        ],
        remappings=[
            ('vineslam/features/corners', '/vineslam/features/corners'),
            ('vineslam/features/planars', '/vineslam/features/planars'),
            ('vineslam/features/planars_less_flat', '/vineslam/features/planars_less_flat'),
            ('vineslam/features/ground_plane', '/vineslam/features/ground_plane'),
            ('imu/data', '/imu/data'),
            ('gps/fix', '/base/fix'),
            ('gps/heading', '/heading_vector'),
            #('odom', '/vineslam/lidar_odom'),
            ('odom', '/odom'),
        ]
    )
    
    return LaunchDescription([
        localization_node
    ])
