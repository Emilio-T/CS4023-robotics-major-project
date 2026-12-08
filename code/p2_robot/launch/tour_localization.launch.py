from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_dir = Path(get_package_share_directory('p2_robot'))
    navigation_dir = Path(get_package_share_directory('turtlebot4_navigation'))

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(navigation_dir / 'launch' / 'localization.launch.py')
        ),
        launch_arguments={
            'map': str(package_dir / 'maps' / 'repfB4_map.yaml'),
            'params': str(package_dir / 'config' / 'localization.yaml'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        localization,
    ])