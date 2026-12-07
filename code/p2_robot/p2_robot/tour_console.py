# Testing to see if the robot can navigate to a specified stop. 
# Still need to adjust behaviors and make a UI. This is just to make sure the dang thing works

import math
from pathlib import Path
import signal
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from p2_robot import tags

# OAK-D camera topics
IMAGE_TOPIC = '/oakd/rgb/preview/image_raw/compressed'
CAMERA_INFO_TOPIC = '/oakd/rgb/preview/camera_info'
# Ignore tags farther than this.
MAX_TAG_DISTANCE = 3.0


class TourRobot(BasicNavigator):
    def __init__(self, config):
        super().__init__(node_name='tour_console')
        self.marker_size = config['marker_size']
        self.tag_poses = config.get('tags') or {}
        self.robot_pose = None
        self.detector = tags.make_detector()
        self.camera_matrix = None
        self.distortion = None
        self.camera_size = None
        self.looking = False
        self.sightings = []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self.read_camera_info,
                                 qos_profile_sensor_data)
        self.create_subscription(CompressedImage, IMAGE_TOPIC, self.read_image,
                                 qos_profile_sensor_data)
        self.last_scan = 0.0
        self.scan_msg = None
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
            self.scan_msg = scan

    def read_pose(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if msg.header.frame_id != 'map' or stamp <= self.pose_stamp:
            return
        self.pose_stamp = stamp
        self.pose_count += 1
        spot = msg.pose.pose
        self.robot_pose = (spot.position.x, spot.position.y,
                           2 * math.atan2(spot.orientation.z, spot.orientation.w))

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

    def read_camera_info(self, msg):
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.distortion = np.array(msg.d, dtype=np.float64)
        self.camera_size = (msg.width, msg.height)

    def read_image(self, msg):
        if not self.looking or self.camera_matrix is None:
            return
        frame = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return

        # If the picture is a different size than camera_info says, scale the camera numbers.
        camera_matrix = self.camera_matrix.copy()
        height, width = frame.shape[:2]
        if self.camera_size[0] > 0 and self.camera_size[1] > 0:
            camera_matrix[0, :] *= width / self.camera_size[0]
            camera_matrix[1, :] *= height / self.camera_size[1]

        found = tags.find_tags(frame, self.detector, camera_matrix, self.distortion,
                               self.marker_size)
        for tag_id, position, facing in found:
            self.sightings.append({'id': tag_id, 'position': position, 'facing': facing,
                                   'frame': msg.header.frame_id, 'stamp': msg.header.stamp})

    def look_for_tag(self, known_only=True, seconds=3.0):
        """Watch the camera for a few seconds. Return the tag seen the most, averaged."""
        # Wait for camera_info, and give the camera a moment to settle after moving.
        deadline = time.monotonic() + 10
        settle = time.monotonic() + 0.5
        while self.camera_matrix is None or time.monotonic() < settle:
            if time.monotonic() > deadline:
                raise RuntimeError(f'No camera info on {CAMERA_INFO_TOPIC}. Is the OAK-D running?')
            rclpy.spin_once(self, timeout_sec=0.05)

        self.sightings = []
        self.looking = True
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.looking = False

        # Group what we saw by tag id, in the robot's base_link frame.
        seen = {}
        unknown = set()
        for sighting in self.sightings:
            tag_id = sighting['id']
            if known_only and tag_id not in self.tag_poses:
                unknown.add(tag_id)
                continue
            try:
                transform = self.tf_buffer.lookup_transform('base_link', sighting['frame'], Time())
            except TransformException as error:
                print(f'  Could not get the camera position on the robot: {error}')
                return None
            tag_base = tags.to_base(sighting['position'], sighting['facing'], transform)
            if math.hypot(tag_base[0], tag_base[1]) > MAX_TAG_DISTANCE:
                continue
            if tag_id not in seen:
                seen[tag_id] = []
            seen[tag_id].append((tag_base, sighting['stamp']))
        for tag_id in sorted(unknown):
            print(f'  Saw tag {tag_id}, but it is not in the tags section of tour_stops.yaml.')

        # Pick the tag we saw the most times. Need at least 3.
        best_id = None
        for tag_id in seen:
            if len(seen[tag_id]) >= 3:
                if best_id is None or len(seen[tag_id]) > len(seen[best_id]):
                    best_id = tag_id
        if best_id is None:
            return None

        poses = []
        for tag_base, stamp in seen[best_id]:
            poses.append(tag_base)
        return {'id': best_id, 'base': tags.average(poses), 'stamp': seen[best_id][-1][1]}

    def set_pose_from_tag(self, tag):
        spot = self.tag_poses[tag['id']]
        x, y, yaw = tags.robot_pose_from_tag((spot['x'], spot['y'], spot['yaw']), tag['base'])
        distance = math.hypot(tag['base'][0], tag['base'][1])
        print(f"  Saw tag {tag['id']} {distance:.2f} m away. Robot is at x {x:.2f}, y {y:.2f},"
              f' heading {math.degrees(yaw):.0f} deg.')

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = tag['stamp']
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance[0] = 0.15 ** 2
        msg.pose.covariance[7] = 0.15 ** 2
        msg.pose.covariance[35] = math.radians(10) ** 2
        self.pose_pub.publish(msg)

    def turn_and_look(self):
        """Look for a tag, turn 45 degrees, and repeat for one full turn."""
        for turn in range(8):
            print('Looking for a tag...')
            tag = self.look_for_tag()
            if tag is not None:
                self.set_pose_from_tag(tag)
                if self.pose_is_good():
                    return True
                print('  AMCL did not settle on that pose.')
            print('Turning a little...')
            if not self.wait_for_motion(self.spin(math.pi / 4, 15), 20):
                print('  The turn was blocked.')
        return False

    def find_open_direction(self, avoid_behind):
        """Use the lidar to find the most open direction.
        Returns (angle in base_link, clearance in meters)."""
        scan = self.scan_msg
        if scan is None:
            return None, 0.0
        # The lidar may be mounted turned on the robot, so get its angle from TF.
        try:
            transform = self.tf_buffer.lookup_transform('base_link', scan.header.frame_id, Time())
            r = transform.transform.rotation
            lidar_yaw = 2 * math.atan2(r.z, r.w)
        except TransformException:
            lidar_yaw = 0.0

        best_angle = None
        best_clearance = 0.0
        # Try every 10 degrees. Clearance is the closest thing within 15 degrees of that way.
        for step in range(36):
            angle = tags.wrap(math.radians(step * 10))
            if avoid_behind and abs(angle) > math.radians(120):
                continue  # don't go back the way we came
            clearance = scan.range_max
            for i in range(len(scan.ranges)):
                distance = scan.ranges[i]
                if not math.isfinite(distance) or distance < scan.range_min:
                    continue
                beam = tags.wrap(scan.angle_min + i * scan.angle_increment + lidar_yaw)
                if abs(tags.wrap(beam - angle)) <= math.radians(15):
                    clearance = min(clearance, distance)
            if clearance > best_clearance:
                best_angle = angle
                best_clearance = clearance
        return best_angle, best_clearance

    def drive_to_open_space(self, avoid_behind):
        angle, clearance = self.find_open_direction(avoid_behind)
        if avoid_behind and clearance < 1.5:
            # Dead end ahead. Going back the way we came is better than nothing.
            angle, clearance = self.find_open_direction(False)
        if angle is None or clearance < 1.0:
            print('  No open direction found.')
            return
        distance = min(1.5, clearance - 0.6)
        print(f'Driving {distance:.1f} m toward open space ({math.degrees(angle):.0f} deg)...')
        if abs(angle) > 0.05:
            if not self.wait_for_motion(self.spin(angle, 15), 20):
                print('  The turn was blocked.')
                return
        if not self.wait_for_motion(self.driveOnHeading(distance, 0.15, 20), 25):
            print('  The drive stopped early.')

    def localize(self):
        if not self.tag_poses:
            raise RuntimeError('No tag poses in tour_stops.yaml. '
                               'Run "ros2 run p2_robot tour_console record" first.')
        # Turn in place looking for a tag. If none, drive somewhere else and try again.
        for trip in range(6):
            if self.turn_and_look():
                print('Localized from a tag.')
                return
            # No tag here, but after driving around AMCL may have figured it out from the walls.
            if trip > 0 and self.pose_is_good():
                print('Localized from the lidar (no tag seen).')
                return
            print('No tag here. Driving somewhere else to look...')
            self.drive_to_open_space(avoid_behind=trip > 0)
        raise RuntimeError('Could not localize after driving around. Ending the session.')

    def check_pose(self):
        """Make sure AMCL is confident. Use a tag to fix it if it is not."""
        if self.pose_is_good():
            return
        print('AMCL is unsure. Looking for a tag to fix it...')
        tag = self.look_for_tag()
        if tag is not None:
            self.set_pose_from_tag(tag)
            if self.pose_is_good():
                return
        print('No usable tag in view. Turning to find one...')
        self.localize()

    def visit(self, stop, frame):
        self.check_pose()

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
            # A failed stop should not end the whole tour. Report it and show the menu again.
            try:
                robot.visit(stops[number - 1], config['frame_id'])
            except RuntimeError as error:
                print(error)
                print('That stop did not work. You can pick it again or choose another.')
        else:
            print('That stop does not exist.')


def record_tags(robot):
    print('Record mode: saves where each tag is on the map.')
    print('AMCL needs a good pose first. For this one-time setup, use 2D Pose Estimate in RViz')
    print('or drive around with the keyboard until AMCL settles.')
    found = {}
    while True:
        choice = input('Point the camera at a tag about 1 m away and press Enter (q to finish): ')
        if choice.strip().lower() == 'q':
            break
        try:
            good = robot.pose_is_good()
        except RuntimeError:
            good = False
        if not good:
            print('AMCL is not sure where the robot is yet. Fix that and try again.')
            continue
        tag = robot.look_for_tag(known_only=False)
        if tag is None:
            print('No tag seen. Move closer or face it more directly and try again.')
            continue
        x, y, yaw = tags.tag_map_pose(robot.robot_pose, tag['base'])
        found[tag['id']] = (x, y, yaw)
        print(f"  Tag {tag['id']}: x {x:.3f}, y {y:.3f}, yaw {yaw:.3f}")

    if found:
        print('\nPaste this into config/tour_stops.yaml in place of the tags line:')
        print('tags:')
        for tag_id in sorted(found):
            x, y, yaw = found[tag_id]
            print(f'  {tag_id}: {{x: {x:.3f}, y: {y:.3f}, yaw: {yaw:.3f}}}')


def start_launch(package, filename, log, args=None):
    command = ['ros2', 'launch', package, filename]
    if args:
        command += args
    return subprocess.Popen(command, stdin=subprocess.DEVNULL,
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def main():
    folder = Path(get_package_share_directory('p2_robot'))
    with (folder / 'config' / 'tour_stops.yaml').open() as file:
        config = yaml.safe_load(file)
    if not config.get('marker_size'):
        print('Set marker_size in config/tour_stops.yaml (black square edge, in meters).')
        return 1
    record = len(sys.argv) > 1 and sys.argv[1] == 'record'

    rclpy.init()
    robot = TourRobot(config)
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
            if record:
                record_tags(robot)
                return 0
            # Nav2 needs a map frame to start, so give AMCL a rough start for now.
            # The tags fix the pose once Nav2 is up.
            robot.call_service('/reinitialize_global_localization')
            robot.update_pose()

            print('Starting Nav2...')
            # Our own Nav2 settings: no driving backwards, turn in place instead.
            nav2_params = folder / 'config' / 'nav2.yaml'
            if not nav2_params.exists():
                raise RuntimeError(f'Missing {nav2_params}. Rebuild p2_robot.')
            print(f'  Nav2 settings: {nav2_params}')
            # Nav2 sometimes gives up while starting when the network is slow.
            # If that happens, stop it and start it again (up to 3 tries).
            for attempt in range(3):
                nav2 = start_launch('turtlebot4_navigation', 'nav2.launch.py', log,
                                    [f'params_file:={nav2_params}'])
                launches.append(nav2)
                try:
                    robot.wait_until_active('/bt_navigator', 90)
                    robot.wait_until_active('/behavior_server', 30)
                    break
                except RuntimeError:
                    if attempt == 2:
                        raise
                    print('  Nav2 did not finish starting. Restarting it...')
                    nav2.send_signal(signal.SIGINT)
                    nav2.wait()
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
