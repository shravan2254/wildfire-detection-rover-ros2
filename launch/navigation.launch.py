import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 1. Configuration Variables
    map_file_path = '/home/chakku/ros2_ws/src/our_bot_description/maps/pekan_map.yaml'
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    # 2. Path to your NEW config file
    params_file = os.path.join(get_package_share_directory('our_bot_description'), 'config', 'nav2_params.yaml')

    return LaunchDescription([

        # Start Navigation2 (The Brain)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_launch_dir, 'bringup_launch.py')),
            launch_arguments={
                'map': map_file_path,
                'use_sim_time': 'true',
                'params_file': params_file,  # <--- UNCOMMENTED THIS LINE
            }.items(),
        ),
    ])
