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
                'lidar.use_gpu': False,
                
                # IMU Configuration
                'imu.use_gyro': False,
                'imu.use_imu': False,
            }
        ],
        remappings=[
            ('imu/data', '/imu/data'),
            ('gps/fix', '/base/fix'),
            ('gps/heading', '/heading_vector'),
            #('odom', '/vineslam/lidar_odom'),
            ('odom', '/odom'),
            #('odom', '/robot/platform/odom'),
        ]
    )
    
    return LaunchDescription([
        localization_node
    ])
