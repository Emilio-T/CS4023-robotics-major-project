from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    package_dir = Path(get_package_share_directory('p2_robot'))
    navigation_dir = Path(get_package_share_directory('turtlebot4_navigation'))
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(navigation_dir / 'launch' / 'localization.launch.py')),
        # Our own AMCL settings (more particles). See config/localization.yaml.
        launch_arguments={'map': str(package_dir / 'maps' / 'repfB4_map.yaml'),
                          'params': str(package_dir / 'config' / 'localization.yaml')}.items(),
    )
    return LaunchDescription([localization])
