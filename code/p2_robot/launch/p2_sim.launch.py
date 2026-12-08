import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg_p2 = get_package_share_directory('p2_robot')
    pkg_tb4 = get_package_share_directory('turtlebot4_gz_bringup')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_tb4, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'world': os.path.join(pkg_p2, 'worlds', 'repfB4_world'),
            'model': 'standard',
            'use_sim_time': 'true',
        }.items()
    )

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_p2, 'launch', 'turtlebot4_spawn_repfb4.launch.py')
        ),
        launch_arguments={
            'model': 'standard',
            'world': 'repfB4',
            'use_sim_time': 'true',
            'localization': 'false',
            'slam': 'false',
            'nav2': 'true',
            'rviz': 'false',
            'x': '0.0',
            'y': '0.0',
            'z': '0.0',
            'yaw': '0.0',
        }.items()
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_p2, 'launch', 'tour_localization.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
        }.items()
    )

    return LaunchDescription([simulation, robot, localization])
