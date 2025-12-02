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
                # ROS-related
                'use_sim_time': True,

                # Frame IDs
                'world_frame_id': 'map_nn2',
                'base_frame_id': 'base_footprint',
                'imu_frame_id': 'imu_link',
                'gps_frame_id': 'gps_link',
                
                # Particle Filter Configuration
                'num_particles': 150,
                'min_translation_update': 0.01,
                'min_rotation_update': 0.001,
                
                # Motion Model Parameters
                'motion_model.sigma_xx': 0.2,
                'motion_model.sigma_yy': 0.1,
                'motion_model.sigma_zz': 0.05,
                'motion_model.sigma_yaw_yaw': 0.015,
                'motion_model.sigma_yaw_trans': 0.02,
                'motion_model.sigma_roll': 0.0001,
                'motion_model.sigma_pitch': 0.015,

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
                'topological_map.dimensions.x': 200.0,
                'topological_map.dimensions.y': 350.0,
                'topological_map.dimensions.square_size': 10.0,
                'grid_map.origin.z': -2.5,
                'grid_map.height': 40.0,
                'grid_map.resolution': 0.25,
                
                # LiDAR Configuration
                'lidar.use_lidar': True,
                
                # IMU Configuration
                'imu.use_gyro': True,
                'imu.use_imu': False,
                'imu.offset_pitch': 0.13,
            }
        ],
        remappings=[
            ('imu/data', '/imu/data'),
            #('imu/data', '/robot/the navigation stack/imu/data'),
            ('gps/fix', '/base/fix'),
            ('gps/heading', '/heading_vector'),
            ('odom', '/odom'),
            #('odom', '/vineslam/lidar_odom'),
            #('odom', '/robot/platform/odom'),
        ]
    )
    
    return LaunchDescription([
        localization_node
    ])
