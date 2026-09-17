import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'our_bot_description'
    pkg_share = get_package_share_directory(pkg_name)

    # 1. Path to your saved RViz file (Hardcoded to your specific folder)
    rviz_config_path = '/home/chakku/ros2_ws/src/our_bot_description/rviz/view_bot.rviz'

    # 2. Path to the Gazebo launch file
    gazebo_launch_path = os.path.join(pkg_share, 'launch', 'gazebo.launch.py')

    return LaunchDescription([
        # A. Start Gazebo + Spawn Robot
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch_path)
        ),

        # B. Start RViz with your saved settings
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_path],
            output='screen'
        )
    ])
