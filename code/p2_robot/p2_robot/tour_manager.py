import math
import subprocess
import time
import argparse
import sys
import yaml
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

GOAL_TIMEOUT = 240  # seconds before giving up on a goal

def load_stops(path):
    """Return (frame_id, list of stop dicts) from a tour stops YAML file."""
    with open(path) as file:
        config = yaml.safe_load(file)
    return config['frame_id'], config['stops']

def find_stop(stops, name):
    """Return the stop whose name matches (ignoring case and spaces), or None."""
    wanted = name.strip().lower()
    for stop in stops:
        if stop['name'].strip().lower() == wanted:
            return stop
    return None

def build_goal(stop, frame_id, stamp):
    """Build a PoseStamped for a stop. Does not send anything."""
    position = stop['pose']['position']
    orientation = stop['pose']['orientation']

    goal = PoseStamped()
    goal.header.frame_id = frame_id
    goal.header.stamp = stamp
    pos = goal.pose.position
    ori = goal.pose.orientation

    pos.x = position['x']
    pos.y = position['y']
    pos.z = position['z']
    ori.x = orientation['x']
    ori.y = orientation['y']
    ori.z = orientation['z']
    ori.w = orientation['w']
    return goal

def yaw_from_quaternion(q):
    """Heading in radians from a quaternion (same math as your odom callback)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))

def describe_pose(pose):
    """Format a pose for printing, e.g. 'x=1.00 y=2.00 yaw=90 deg'."""
    yaw = math.degrees(yaw_from_quaternion(pose.orientation))
    return f'x={pose.position.x:.2f} y={pose.position.y:.2f} yaw={yaw:.0f} deg'

def wait_until_active(name, timeout=30):
    """Block until a lifecycle node (like /bt_navigator) reports 'active'."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            result = subprocess.run(['ros2', 'lifecycle', 'get', name], capture_output=True, text=True, timeout=5)
            if result.stdout.strip().startswith('active'):
                return True
        except subprocess.TimeoutExpired:
            pass # Try again if the call was slow
        time.sleep(1)
    return False

# Separate tour manager node
class TourManager(BasicNavigator):
    def __init__(self):
        super().__init__(node_name = 'tour_manager')
        self.pose = None
        qos = QoSProfile(depth = 1, reliability = ReliabilityPolicy.RELIABLE, durability = DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, qos)

    def on_pose(self, msg):
        self.pose = msg.pose.pose

    def wait_for_pose(self, timeout = 5.0):
        """Spin until a pose arrives; return it, or None on timeout."""
        deadline = time.monotonic() + timeout
        while self.pose is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.pose

    def go_to(self, goal, timeout = GOAL_TIMEOUT):
        """Send a goal, print progress, and return Nav2's TaskResult."""
        if not self.goToPose(goal):
            print('Nav2 rejected the goal.')
            return TaskResult.FAILED

        start = last_report = time.monotonic()
        timed_out = False
        while not self.isTaskComplete():  # This call also waits ~0.1 s, so no sleep
            now = time.monotonic()
            feedback = self.getFeedback()
            if feedback and now - last_report > 2.0:
                print(f'  {feedback.distance_remaining:.1f} m to go')
                last_report = now
            if not timed_out and now - start > timeout:
                print('Timed out, cancelling.')
                self.cancelTask() 
                timed_out = True
        return self.getResult()

def main():
    # Optional path argument lets you run this without building the workspace
    parser = argparse.ArgumentParser()
    parser.add_argument('stop', nargs='?', help='stop name, e.g. "Back door"')
    parser.add_argument('--config', type=Path, help='path to tour_stops.yaml')
    parser.add_argument('--send', action='store_true', help='actually drive to the stop (default is a dry run)')
    args = parser.parse_args()

    if args.send and not args.stop:
        parser.error('--send needs a stop name')

    config_path = args.config or (Path(get_package_share_directory('p2_robot')) / 'config' / 'tour_stops.yaml')

    frame_id, stops = load_stops(config_path)
    print(f'Loaded {len(stops)} stops in frame "{frame_id}":')

    # Resolve the stop before touching ROS, so a typo fails fast
    stop = None
    if args.stop:
        stop = find_stop(stops, args.stop)
        if stop is None:
            names = ', '.join(s['name'] for s in stops)
            print(f'No stop named "{args.stop}". Choose from: {names}')
            return 1

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    manager = TourManager()
    try:
         # Make sure localization and Nav2 are both running
        for node_name in ('/amcl', '/bt_navigator'):
            if not wait_until_active(node_name):
                print(f'{node_name} is not active. Is Nav2 running?')
                return 1
            print(f'{node_name}: active')

        # Get the robot's current predicted position
        pose = manager.wait_for_pose()
        if pose is None:
            print('No /amcl_pose received. Set a pose estimate in RViz.')
            return 1
        print(f'Robot pose: {describe_pose(pose)}')

        # Build the goal for the requested stop
        if stop is not None:
            goal = build_goal(stop, frame_id, manager.get_clock().now().to_msg())
            print(f"Goal '{stop['name']}': {describe_pose(goal.pose)} in frame '{goal.header.frame_id}'")
            print('(dry run: goal not sent)')

            if not args.send:
                print('(dry run: add --send to drive there)')
                return 0
            result = manager.go_to(goal)
            print(f'Result: {result.name}')
            return 0 if result == TaskResult.SUCCEEDED else 1

        return 0
    except KeyboardInterrupt:
        print('Interrupted.')
        return 130
    finally:
        if not manager.isTaskComplete():
            manager.cancelTask()
        manager.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    sys.exit(main())