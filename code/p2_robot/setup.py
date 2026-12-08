import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'p2_robot'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'maps'),
            ['maps/repfB4_map.yaml', 'maps/repfB4_map.pgm']),
        (os.path.join('share', package_name, 'config'),
            ['config/tour_stops.yaml', 'config/nav2.yaml',
             'config/localization.yaml', 'config/nav_to_pose_bt.xml']),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'ui_generation'),
            ['p2_robot/ui_generation/index.html',
            'p2_robot/ui_generation/script.js',
            'p2_robot/ui_generation/style.css',
            'p2_robot/ui_generation/repfB4_map.png']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'controller = p2_robot.controller:main',
            'tour_console = p2_robot.tour_console:main',
            'tour_manager = p2_robot.tour_manager:main',
            'ui_server = p2_robot.ui_server:main',
        ],
    },
)
