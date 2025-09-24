from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('vineslam_graphslam')
    
    # Parameters file
    default_params_file = os.path.join(pkg_dir, 'config', 'config.yaml')
    
    # Declare launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time if true'
    )
    
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Full path to the ROS2 parameters file to use'
    )
    
    # Topic remappings
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        default_value='/odom',
        description='Wheel odometry topic name'
    )
    
    gps_topic_arg = DeclareLaunchArgument(
        'gps_topic', 
        default_value='/base/fix',
        description='GPS NavSatFix topic name'
    )
    
    lidar_topic_arg = DeclareLaunchArgument(
        'lidar_topic',
        default_value='/rslidar_points',
        description='LiDAR PointCloud2 topic name'
    )
    
    # Visualization options
    publish_tf_arg = DeclareLaunchArgument(
        'publish_tf',
        default_value='true',
        description='Whether to publish TF transforms'
    )
    
    # GTSAM SLAM Node
    gtsam_slam_node = Node(
        package='vineslam_graphslam',
        executable='vineslam_graphslam',
        name='vineslam_graphslam',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        remappings=[
            ('odom', LaunchConfiguration('odom_topic')),
            ('gps/fix', LaunchConfiguration('gps_topic')),
            ('lidar/points', LaunchConfiguration('lidar_topic')),
        ]
    )
    
    return LaunchDescription([
        # Arguments
        use_sim_time_arg,
        params_file_arg,
        odom_topic_arg,
        gps_topic_arg, 
        lidar_topic_arg,
        publish_tf_arg,
        
        # Nodes
        gtsam_slam_node,
    ])
