# Adapted from p2_real.launch.py
# 
# Runs the p2_robot controller on a real-world TurtleBot 4.
import math
import shlex
import tempfile
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Seconds after launch
INITIAL_POSE_DELAY = 8.0
NAV2_DELAY = 16.0
TOUR_MANAGER_DELAY = 30.0  # The manager also waits for /amcl and /bt_navigator itself
UI_DELAY = 5.0

# Starting-pose uncertainty (variance)
POSE_VAR_XY = 0.05
POSE_VAR_YAW = 0.03

ARGUMENTS = [
    DeclareLaunchArgument('init_x', default_value = '3.51',
                          description = 'Starting x in the map frame (m)'),
    DeclareLaunchArgument('init_y', default_value = '2.68',
                          description = 'Starting y in the map frame (m)'),
    DeclareLaunchArgument('init_yaw', default_value = '160',
                          description = 'Starting heading in the map frame (rad)'),
    DeclareLaunchArgument('rviz', default_value='true',
                          choices=['true', 'false'], description='Start rviz.'),
    DeclareLaunchArgument('controller', default_value = 'true',
                          description = 'Run the p2 controller. Nav2 now sends its commands '
                                      'to /cmd_vel_nav2 and the controller passes them on,'),
    DeclareLaunchArgument('tour_args', default_value = '',
                          description =' Arguments for tour_manager, e.g. "--tour --send". '
                                      'Empty = do not start the tour manager.'),
    DeclareLaunchArgument('ui', default_value='true',
                          choices=['true', 'false'],
                          description='Start the web UI server.'),
    DeclareLaunchArgument('ui_port', default_value='8000',
                          description='Port that serves the web page.'),
    DeclareLaunchArgument('open_browser', default_value='true',
                          choices=['true', 'false'],
                          description='Open the UI in a browser.'),
]

def nav2_params_with_bt(package_dir):
    """Copy config/nav2.yaml to a temp file with the full path to our behavior tree filled in."""
    with open(package_dir / 'config' / 'nav2.yaml') as file:
        params = yaml.safe_load(file)
    bt_file = package_dir / 'config' / 'nav_to_pose_bt.xml'
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(bt_file)
    temp = tempfile.NamedTemporaryFile('w', prefix='p2_nav2_', suffix='.yaml', delete=False)
    with temp:
        yaml.safe_dump(params, temp)
    return temp.name

def launch_setup(context):
    # Directories
    package_dir = Path(get_package_share_directory('p2_robot'))
    navigation_dir = Path(get_package_share_directory('turtlebot4_navigation'))
    viz_dir = Path(get_package_share_directory('turtlebot4_viz'))

    # 1. Localization (map server + AMCL), using the existing launch file
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(package_dir / 'launch' / 'tour_localization.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
        }.items(),
    )

    # 2. RViz
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(viz_dir / 'launch' / 'view_navigation.launch.py')),
        condition=IfCondition(LaunchConfiguration('rviz')))

    # 3. Initial pose, published a few times so AMCL is sure to catch one
    x = float(LaunchConfiguration('init_x').perform(context))
    y = float(LaunchConfiguration('init_y').perform(context))
    yaw = float(LaunchConfiguration('init_yaw').perform(context))
    covariance = [0.0] * 36
    covariance[0] = POSE_VAR_XY
    covariance[7] = POSE_VAR_XY
    covariance[35] = POSE_VAR_YAW
    pose = (
        '{header: {frame_id: map}, pose: {pose: {'
        f'position: {{x: {x}, y: {y}, z: 0.0}}, '
        f'orientation: {{x: 0.0, y: 0.0, z: {math.sin(yaw / 2.0)}, w: {math.cos(yaw / 2.0)}}}'
        f'}}, covariance: {covariance}}}}}'
    )
    initial_pose = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '-t', '5', '-r', '1', '/initialpose',
             'geometry_msgs/msg/PoseWithCovarianceStamped', pose],
        output='screen')

    # 4. Nav2 with our own params
    nav2_arguments = {'params_file': nav2_params_with_bt(package_dir)}
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(navigation_dir / 'launch' / 'nav2.launch.py')),
        launch_arguments=nav2_arguments.items())

    actions = [
        localization,
        rviz,
        TimerAction(period=INITIAL_POSE_DELAY, actions=[initial_pose]),
        TimerAction(period=NAV2_DELAY, actions=[nav2]),
        # Reactive layer: passes Nav2's commands to the motors unless a higher-priority
        # behavior (bump, keyboard, escape) takes over.
        Node(package='p2_robot', executable='controller', name='controller',
             output='screen', condition=IfCondition(LaunchConfiguration('controller'))),
    ]

    # 5. Tour manager (one-shot for now; becomes a long-running node with the UI)
    tour_args = LaunchConfiguration('tour_args').perform(context).strip()
    if tour_args:
        tour_manager = ExecuteProcess(
            cmd=['ros2', 'run', 'p2_robot', 'tour_manager'] + shlex.split(tour_args),
            output='screen')
        actions.append(TimerAction(period=TOUR_MANAGER_DELAY, actions=[tour_manager]))

    # 6. Web UI: a small web server to connect UI and tour_manager
    if LaunchConfiguration('ui').perform(context) == 'true':
        port = LaunchConfiguration('ui_port').perform(context)
        actions.append(
            Node(package='p2_robot', executable='ui_server', name='ui_server',
                 output='screen',
                 arguments=[str(package_dir / 'ui_generation'), port]))
        if LaunchConfiguration('open_browser').perform(context) == 'true':
            actions.append(TimerAction(period=UI_DELAY, actions=[
                ExecuteProcess(cmd=['xdg-open', f'http://localhost:{port}'])]))

    return actions

def generate_launch_description():
    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(OpaqueFunction(function=launch_setup))
    
    return ld
