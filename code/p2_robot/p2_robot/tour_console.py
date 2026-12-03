# Testing to see if the robot can navigate to a specified stop. 
# Still need to adjust behaviors and make a UI. This is just to make sure the dang thing works

import math
from pathlib import Path
import signal
import subprocess
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty


class TourRobot(BasicNavigator):
    def __init__(self):
        super().__init__(node_name='tour_console')
        self.last_scan = 0.0
        self.pose_stamp = 0
        self.good_poses = 0
        self.pose_count = 0
        self.last_std = (0.0, 0.0, 0.0)
        self.my_clients = {}
        self.create_subscription(LaserScan, '/scan', self.read_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.read_pose,
                                 qos_profile_sensor_data)

    def get_client(self, srv_type, name):
        # Reuse one client per service so we don't keep making new ones.
        if name not in self.my_clients:
            self.my_clients[name] = self.create_client(srv_type, name)
        return self.my_clients[name]

    def wait_until_active(self, name, seconds=120):
        """Wait for a ROS node to finish starting."""
        client = self.get_client(GetState, name + '/get_state')
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
                result = future.result()
                if result is not None and result.current_state.label == 'active':
                    return
            rclpy.spin_once(self, timeout_sec=1.0)
        raise RuntimeError(f'{name} inactive. Check the launch logs.')

    def call_service(self, name):
        client = self.get_client(Empty, name)
        if not client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError(f'{name} is not available.')
        future = client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        if not future.done():
            raise RuntimeError(f'{name} did not respond.')

    def read_scan(self, scan):
        if scan.ranges:
            self.last_scan = time.monotonic()

    def read_pose(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if msg.header.frame_id != 'map' or stamp <= self.pose_stamp:
            return
        self.pose_stamp = stamp
        self.pose_count += 1

        # AMCL reports variance in x, y and heading. Count consecutive good readings.
        variance = msg.pose.covariance
        self.last_std = (math.sqrt(max(0.0, variance[0])),
                         math.sqrt(max(0.0, variance[7])),
                         math.degrees(math.sqrt(max(0.0, variance[35]))))
        if (0 <= variance[0] <= 0.25**2 and 0 <= variance[7] <= 0.25**2
                and 0 <= variance[35] <= math.radians(15)**2):
            self.good_poses += 1
        else:
            self.good_poses = 0

    def update_pose(self):
        # AMCL may need a new scan update when the robot is standing still.
        # Count poses instead of comparing timestamps, because the robot's clock
        # and this computer's clock are not always in sync.
        for i in range(10):
            rclpy.spin_once(self, timeout_sec=0.0)
        start = self.pose_count
        for attempt in range(3):
            self.call_service('/request_nomotion_update')
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
                if self.pose_count > start:
                    return
        raise RuntimeError('No fresh AMCL pose. Check the lidar and localization launch.')

    def wait_for_motion(self, accepted, seconds):
        if not accepted:
            return False
        deadline = time.monotonic() + seconds
        while not self.isTaskComplete():
            if time.monotonic() > deadline or time.monotonic() - self.last_scan > 2:
                self.cancelTask()
                raise RuntimeError('Motion timed out or lidar stopped updating.')
        return self.getResult() == TaskResult.SUCCEEDED

    def pose_is_good(self, tries=5):
        # One reading is not enough for 3 good in a row, so ask AMCL a few times
        # while the robot is standing still.
        for attempt in range(tries):
            self.update_pose()
            x_std, y_std, yaw_std = self.last_std
            print(f'  AMCL spread: x {x_std:.2f} m, y {y_std:.2f} m, heading {yaw_std:.1f} deg'
                  f' ({self.good_poses} good in a row)')
            if self.good_poses >= 3:
                return True
        return False

    def localize(self):
        print('Turning to localize...')
        if not self.wait_for_motion(self.spin(math.pi, 40), 45):
            raise RuntimeError('Localization turn failed.')
        if self.pose_is_good():
            return

        print('Still uncertain. Moving forward a little and turning again...')
        if not self.wait_for_motion(self.driveOnHeading(0.30, 0.08, 10), 15):
            raise RuntimeError('Could not complete the short forward drive.')
        if not self.wait_for_motion(self.spin(2 * math.pi, 40), 45):
            raise RuntimeError('Second localization turn failed.')
        if not self.pose_is_good():
            raise RuntimeError('Still unsure of the location. Ending the session.')

    def visit(self, stop, frame):
        if not self.pose_is_good():
            raise RuntimeError('Localization is uncertain. No goal was sent.')

        point = stop['pose']['position']
        facing = stop['pose']['orientation']
        goal = PoseStamped()
        goal.header.frame_id = frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = point['x']
        goal.pose.position.y = point['y']
        goal.pose.position.z = point['z']
        goal.pose.orientation.x = facing['x']
        goal.pose.orientation.y = facing['y']
        goal.pose.orientation.z = facing['z']
        goal.pose.orientation.w = facing['w']
        print(f"Going to {stop['name']}...")
        if self.wait_for_motion(self.goToPose(goal), 240):
            print(f"Reached {stop['name']}.")
        else:
            print('Nav2 could not reach that stop.')


def show_menu(robot, config):
    stops = config['stops']
    while True:
        for number, stop in enumerate(stops, start=1):
            print(f"{number}. {stop['name']}")
        choice = input('Pick a stop, or q to quit: ').strip().lower()
        if choice == 'q':
            return
        try:
            number = int(choice)
        except ValueError:
            print('Enter a stop number.')
            continue
        if 1 <= number <= len(stops):
            robot.visit(stops[number - 1], config['frame_id'])
        else:
            print('That stop does not exist.')


def start_launch(package, filename, log):
    return subprocess.Popen(['ros2', 'launch', package, filename], stdin=subprocess.DEVNULL,
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def main():
    folder = Path(get_package_share_directory('p2_robot'))
    with (folder / 'config' / 'tour_stops.yaml').open() as file:
        config = yaml.safe_load(file)

    rclpy.init()
    robot = TourRobot()
    launches = []
    log_dir = Path.home() / '.ros' / 'log'
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / f'tour-console-{time.time_ns()}.log'
    print(f'Launch output: {log_path}')
    with log_path.open('w') as log:
        try:
            print('Loading the B4 map and opening RViz...')
            launches.append(start_launch('p2_robot', 'tour_localization.launch.py', log))
            launches.append(start_launch('turtlebot4_viz', 'view_navigation.launch.py', log))
            robot.wait_until_active('/map_server')
            robot.wait_until_active('/amcl')
            robot.call_service('/reinitialize_global_localization')
            robot.update_pose()

            print('Starting Nav2...')
            launches.append(start_launch('turtlebot4_navigation', 'nav2.launch.py', log))
            robot.wait_until_active('/bt_navigator')
            robot.wait_until_active('/behavior_server')
            robot.update_pose()
            robot.localize()
            show_menu(robot, config)
        except (EOFError, KeyboardInterrupt):
            print('Closing tour console.')
        except (RuntimeError, subprocess.SubprocessError) as error:
            print(error)
            return 1
        finally:
            for launch in reversed(launches):
                if launch.poll() is None:
                    launch.send_signal(signal.SIGINT)
            for launch in launches:
                launch.wait()
            robot.destroy_node()
            rclpy.try_shutdown()
    return 0
