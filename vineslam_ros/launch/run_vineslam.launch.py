from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.actions import IncludeLaunchDescription
import os

def generate_launch_description():
    # Caminho base para o package vineslam_ros
    pkg_vineslam = FindPackageShare("vineslam_ros").find("vineslam_ros")

    # Define os paths dos 3 launch files
    launch_file_1 = os.path.join(pkg_vineslam, "launch", "run_lidar_odometry.launch.py")
    launch_file_2 = os.path.join(pkg_vineslam, "launch", "run_mapping.launch.py")
    launch_file_3 = os.path.join(pkg_vineslam, "launch", "run_localization.launch.py")

    return LaunchDescription([
        #IncludeLaunchDescription(
            #PythonLaunchDescriptionSource(launch_file_1)
        #),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file_2)
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file_3)
        ),
    ])
