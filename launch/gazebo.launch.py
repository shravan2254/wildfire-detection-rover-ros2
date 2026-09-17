from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction
from launch.actions import SetEnvironmentVariable


def generate_launch_description():
    share_dir = get_package_share_directory('our_bot_description')

    xacro_file = os.path.join(share_dir, 'urdf', 'our_bot.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    robot_urdf = robot_description_config.toxml()

    # --- FIX 1: Define the World Path ---
    world_path = '/home/chakku/ros2_ws/src/our_bot_description/worlds/pekan.world'
    # ------------------------------------

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {'robot_description': robot_urdf}
        ]
    )
    
    set_model_path = SetEnvironmentVariable(
    name='GAZEBO_MODEL_PATH',
    value='/home/chakku/ros2_ws/src/our_bot_description/models'
)

    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'),
                'launch',
                'gzserver.launch.py'
            ])
        ]),
        # --- FIX 2: Tell Gazebo to load YOUR world, not the empty one ---
        launch_arguments={'world': world_path}.items()
        # ----------------------------------------------------------------
    )

    gazebo_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'),
                'launch',
                'gzclient.launch.py'
            ])
        ])
    )

    urdf_spawn_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'our_bot',
            '-topic', 'robot_description',
            '-z', '0.1' 
        ],
        output='screen'
    )
    delayed_spawn = TimerAction(
    period=5.0,   # wait 5 seconds for Gazebo
    actions=[urdf_spawn_node]
    )
    
    
    static_map_odom_tf = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='static_map_odom_tf',
    arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
    parameters=[{'use_sim_time': True}]
    )
    
    
    return LaunchDescription([
        set_model_path,
        robot_state_publisher_node,
        gazebo_server,
        gazebo_client,
        delayed_spawn,
        static_map_odom_tf,
    ])
