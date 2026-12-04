# Adapted from p1_sim.launch.py
# 
# Runs the p2_robot controller on a real-world TurtleBot 4.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('namespace', default_value='',
                          description='Robot namespace'),
]

def generate_launch_description():
    controller = Node(
        package='p2_robot',
        executable='controller',
        name='controller',
        output='screen',
    )

    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(controller)
    
    return ld
