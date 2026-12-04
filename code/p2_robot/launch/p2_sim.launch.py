
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
    DeclareLaunchArgument,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_p2 = get_package_share_directory('p2_robot')
    pkg_tb4 = get_package_share_directory('turtlebot4_gz_bringup')
    pkg_create = get_package_share_directory('irobot_create_gz_bringup')
    pkg_tb4_desc = get_package_share_directory('turtlebot4_description')
    pkg_create_desc = get_package_share_directory('irobot_create_description')
    pkg_tb4_plugins = get_package_share_directory('turtlebot4_gz_gui_plugins')
    pkg_create_plugins = get_package_share_directory('irobot_create_gz_plugins')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(pkg_p2, 'worlds', 'repfB4_world.sdf')
    gui_config = os.path.join(pkg_tb4, 'gui', 'standard', 'gui.config')

    gz_sim = os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')
    spawn = os.path.join(pkg_tb4, 'launch', 'turtlebot4_spawn.launch.py')

    resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=':'.join([
            os.path.dirname(world_file),
            os.path.join(pkg_tb4, 'worlds'),
            os.path.join(pkg_create, 'worlds'),
            os.path.dirname(pkg_tb4_desc),
            os.path.dirname(pkg_create_desc),
        ])
    )

    plugin_path = SetEnvironmentVariable(
        name='GZ_GUI_PLUGIN_PATH',
        value=':'.join([
            os.path.join(pkg_tb4_plugins, 'lib'),
            os.path.join(pkg_create_plugins, 'lib'),
        ])
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim),
        launch_arguments={
            'gz_args': f'-r -v 4 {world_file}',
        }.items()
    )   

    # Wait for Gazebo to initialize before spawning the robot.
    robot = TimerAction(
        period=8.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(spawn),
                launch_arguments={
                    'model': 'standard',
                    'use_sim_time': 'true',
                    'world': 'repfB4',
                    'x': '0.0',
                    'y': '0.0',
                    'z': '0.1',
                    'yaw': '0.0',
                    'localization': 'false',
                    'slam': 'false',
                    'nav2': 'false',
                }.items()
            )
        ]
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
    )
    controller = Node(
        package='p2_robot',
        executable='controller',
        name='controller',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        resource_path,
        plugin_path,
        gazebo,
        clock_bridge,
        robot,
        controller,
    ])
