# Finds the robot on the map using the ArUco tags on the walls, then tells AMCL.
# The tag math is in tags.py.

import math
import time
import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import TaskResult
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener
from p2_robot import tags

IMAGE_TOPIC = '/oakd/rgb/preview/image_raw/compressed'
CAMERA_INFO_TOPIC = '/oakd/rgb/preview/camera_info'
MAX_TAG_DISTANCE = 3.0   # m, ignore tags farther than this
LOOK_TIME = 1.5          # s to watch the camera before deciding no tag is in view
MIN_SIGHTINGS = 3        # a tag has to be seen at least this many times to be trusted
TURN_STEP = math.pi / 4  # turn 45 degrees between looks
TURN_STEPS = 8
TURN_TIMEOUT = 20.0

# Checking AMCL against the map
FIT_TOLERANCE = 0.10     # m, a lidar point this close to a map wall counts as "on the wall"
FIT_THRESHOLD = 0.60     # fraction of lidar points that must be on a wall to trust AMCL.
                         # Tune on the robot: it prints the score every time it checks.
MIN_FIT_POINTS = 50      # need at least this many lidar points to score a scan
FIT_PASSES = 2           # AMCL has to pass this many checks in a row, with driving in between

# Exploring when lost
EXPLORE_DISTANCE = 1.5   # m, longest drive toward open space in one round
EXPLORE_SPEED = 0.15     # m/s
WALL_MARGIN = 0.6        # m, don't drive closer to a wall than this
HELP_EVERY = 3           # ask a person for help every this many exploring rounds

# Using tags the robot sees while driving
WATCH_EVERY = 0.3
WATCH_WINDOW = 2.0       # s, a tag has to be seen MIN_SIGHTINGS times within this to be used
CORRECT_EVERY = 10.0
MIN_CORRECTION = 0.3     # m, only fix the pose if AMCL is off by more than this
MIN_CORRECTION_YAW = math.radians(10)  # or if its heading is off by more than this
TAG_FIT_THRESHOLD = 0.40


class TagLocalizer:
    """Uses the ArUco tags to tell AMCL where the robot is."""

    def __init__(self, node, config_path):
        self.node = node
        with open(config_path) as file:
            config = yaml.safe_load(file)
        self.marker_size = config['marker_size']
        self.tag_poses = config.get('tags') or {}

        self.detector = tags.make_detector()
        self.camera_matrix = None
        self.distortion = None
        self.camera_size = None
        self.looking = False
        self.sightings = []
        self.last_watch = 0.0
        self.last_correction = 0.0
        self.scan = None
        self.wall_distance = None  # distance (in cells) from each map cell to the nearest wall
        self.map_info = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.pose_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.reinit_client = node.create_client(Empty, '/reinitialize_global_localization')
        node.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self.read_camera_info,
                                 qos_profile_sensor_data)
        node.create_subscription(CompressedImage, IMAGE_TOPIC, self.read_image,
                                 qos_profile_sensor_data)
        node.create_subscription(LaserScan, '/scan', self.read_scan, qos_profile_sensor_data)
        # The map server only sends the map once, so ask for the saved copy
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', self.read_map, map_qos)

    def read_camera_info(self, msg):
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.distortion = np.array(msg.d, dtype=np.float64)
        self.camera_size = (msg.width, msg.height)

    def read_scan(self, msg):
        self.scan = msg

    def read_map(self, msg):
        """Work out, for every map cell, how far it is to the nearest wall.
        Then checking a lidar point is just one lookup (see scan_fit)."""
        width = msg.info.width
        height = msg.info.height
        grid = np.array(msg.data, dtype=np.int16).reshape(height, width)
        # distanceTransform measures the distance to the nearest 0, so walls are 0
        not_wall = np.where(grid >= 65, 0, 255).astype(np.uint8)
        self.wall_distance = cv2.distanceTransform(not_wall, cv2.DIST_L2, 5)
        self.map_info = msg.info

    def read_image(self, msg):
        # While looking for a tag, use every picture. Otherwise only check one now and then,
        # so a tag the robot drives past can still fix the pose.
        if self.camera_matrix is None:
            return
        if not self.looking:
            if time.monotonic() - self.last_watch < WATCH_EVERY:
                return
            self.last_watch = time.monotonic()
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
                                   'frame': msg.header.frame_id, 'stamp': msg.header.stamp,
                                   'seen': time.monotonic()})
        if not self.looking and found:
            self.correct_while_driving()

    def look_for_tag(self, seconds=LOOK_TIME):
        """Watch the camera for a few seconds. Return the known tag seen the most
        or None if no known tag was seen enough times."""
        # Wait for camera_info, and give the camera a moment to settle after moving.
        deadline = time.monotonic() + 10
        settle = time.monotonic() + 0.5
        while self.camera_matrix is None or time.monotonic() < settle:
            if time.monotonic() > deadline:
                print(f'No camera info on {CAMERA_INFO_TOPIC}. Is the OAK-D running?')
                return None
            rclpy.spin_once(self.node, timeout_sec=0.05)

        self.sightings = []
        self.looking = True
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.looking = False

        return self.best_tag(self.sightings)

    def best_tag(self, sightings):
        """The known tag seen the most (at least MIN_SIGHTINGS times), averaged, or None."""
        # Group what we saw by tag id, in the robot's base_link frame.
        seen = {}
        unknown = set()
        for sighting in sightings:
            tag_id = sighting['id']
            if tag_id not in self.tag_poses:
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

        # Pick the tag we saw the most times.
        best_id = None
        for tag_id in seen:
            if len(seen[tag_id]) >= MIN_SIGHTINGS:
                if best_id is None or len(seen[tag_id]) > len(seen[best_id]):
                    best_id = tag_id
        if best_id is None:
            return None

        poses = []
        for tag_base, stamp in seen[best_id]:
            poses.append(tag_base)
        return {'id': best_id, 'base': tags.average(poses), 'stamp': seen[best_id][-1][1]}

    def set_pose_from_tag(self, tag):
        """Work out the robot pose from a tag and send it to AMCL as its new pose, but only
        if the lidar scan fits the map at that pose. Returns True if the pose was sent."""
        spot = self.tag_poses[tag['id']]
        x, y, yaw = tags.robot_pose_from_tag((spot['x'], spot['y'], spot['yaw']), tag['base'])
        distance = math.hypot(tag['base'][0], tag['base'][1])
        print(f"  Saw tag {tag['id']} {distance:.2f} m away. Robot is at x {x:.2f}, y {y:.2f},"
              f' heading {math.degrees(yaw):.0f} deg.')

        # Only trust the tag if the lidar agrees with it, a bad reading can't make things worse
        fit = self.scan_fit((x, y, yaw))
        if fit is not None and fit < TAG_FIT_THRESHOLD:
            print(f'  The map does not match this tag (scan fit {fit * 100:.0f}%), ignoring it.')
            return False

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        # Use the camera's timestamp
        msg.header.stamp = tag['stamp']
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance[0] = 0.15 ** 2
        msg.pose.covariance[7] = 0.15 ** 2
        msg.pose.covariance[35] = math.radians(10) ** 2
        self.pose_pub.publish(msg)
        return True

    def correct_while_driving(self):
        """Moves AMCL to the tag's pose if AMCL has drifted and the map agrees with the tag."""
        if self.wall_distance is None or self.scan is None:
            return  # can't check the tag against the map yet (and can't wait inside a callback)

        # keep sightings from the last couple of seconds
        recent = []
        for sighting in self.sightings:
            if time.monotonic() - sighting['seen'] < WATCH_WINDOW:
                recent.append(sighting)
        self.sightings = recent

        if time.monotonic() - self.last_correction < CORRECT_EVERY:
            return
        tag = self.best_tag(self.sightings)
        if tag is None:
            return

        # Nothing to fix if AMCL already agrees with the tag
        spot = self.tag_poses[tag['id']]
        x, y, yaw = tags.robot_pose_from_tag((spot['x'], spot['y'], spot['yaw']), tag['base'])
        current = self.robot_pose()
        if current is not None:
            off = math.hypot(x - current[0], y - current[1])
            turned = abs(tags.wrap(yaw - current[2]))
            if off < MIN_CORRECTION and turned < MIN_CORRECTION_YAW:
                return

        print('Tag seen while driving:')
        if self.set_pose_from_tag(tag):
            self.last_correction = time.monotonic()
            self.sightings = []

    def turn(self, angle):
        """Turn in place with Nav2's spin behavior. Returns True if the turn finished."""
        if not self.node.spin(angle, 15):
            return False
        deadline = time.monotonic() + TURN_TIMEOUT
        while not self.node.isTaskComplete():  # this also spins the node for ~0.1 s
            if time.monotonic() > deadline:
                self.node.cancelTask()
                return False
        return self.node.getResult() == TaskResult.SUCCEEDED

    def turn_and_look(self, allow_turning, check_map=False):
        """Look for a tag and give AMCL the robot pose from it."""
        if not self.tag_poses:
            print('No tag poses in tour_stops.yaml, so the tags cannot be used.')
            return False

        turns = 0
        if allow_turning:
            turns = TURN_STEPS
        for turn in range(turns + 1):
            print('Looking for a tag...')
            tag = self.look_for_tag()
            if tag is not None and self.set_pose_from_tag(tag):
                return 'tag'
            # No tag here. AMCL might already be right, so check it against the map
            # before turning any more. Returns 'map' if it fits.
            if check_map and self.pose_verified():
                return 'map'
            if turn < turns:
                print('  No tag in view. Turning a little...')
                if not self.turn(TURN_STEP):
                    print('  The turn was blocked.')
        print('No tag seen.')
        return False

    def correct_from_tag(self):
        """At a stop, the stop's tag should be in view. Use it to fix any drift.
        Returns True if the pose was corrected."""
        tag = self.look_for_tag(seconds=2.0)
        if tag is None:
            print('  No tag in view here, keeping the current pose.')
            return False
        return self.set_pose_from_tag(tag)

    def check_at_stop(self):
        """Called when the robot reaches a stop. Fix drift with the stop's tag if it is
        in view. If not, check AMCL against the map"""
        if self.correct_from_tag():
            return
        print('  Checking the pose against the map instead...')
        if self.pose_verified():
            return
        print('  The pose does not fit the map here. Finding where I am again...')
        self.localize(allow_moving=True)

    def wait_for_task(self, timeout):
        """Wait for a Nav2 drive to finish. Returns True if it succeeded."""
        deadline = time.monotonic() + timeout
        while not self.node.isTaskComplete():  # this also spins the node for ~0.1 s
            if time.monotonic() > deadline:
                self.node.cancelTask()
                return False
        return self.node.getResult() == TaskResult.SUCCEEDED

    def robot_pose(self):
        """AMCL's latest pose as (x, y, yaw), or None."""
        pose = self.node.pose
        if pose is None:
            return None
        yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)
        return pose.position.x, pose.position.y, yaw

    def scan_fit(self, pose=None):
        """Lay the latest lidar scan over the map at the given pose and return
        the fraction of lidar points that land on a map wall, or None if
        it can't check."""
        # Wait a few seconds for the map and a scan if we don't have them yet
        deadline = time.monotonic() + 5
        while self.wall_distance is None or self.scan is None:
            if time.monotonic() > deadline:
                print('  No map or lidar scan to check the pose against.')
                return None
            rclpy.spin_once(self.node, timeout_sec=0.1)

        robot = pose  # a pose to check, or AMCL's pose if none was given
        if robot is None:
            robot = self.robot_pose()
        if robot is None:
            return None
        robot_x, robot_y, robot_yaw = robot

        # Where the lidar sits on the robot
        scan = self.scan
        try:
            transform = self.tf_buffer.lookup_transform('base_link', scan.header.frame_id, Time())
        except TransformException as error:
            print(f'  Could not get the lidar position on the robot: {error}')
            return None
        t = transform.transform.translation
        r = transform.transform.rotation
        lidar_x = t.x
        lidar_y = t.y
        lidar_yaw = 2 * math.atan2(r.z, r.w)

        info = self.map_info
        resolution = info.resolution
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y

        hits = 0
        points = 0
        for i in range(len(scan.ranges)):
            distance = scan.ranges[i]
            if not math.isfinite(distance) or distance < scan.range_min or distance >= scan.range_max:
                continue  # no return on this beam, nothing to check
            angle = scan.angle_min + i * scan.angle_increment

            # Lidar point in the robot's frame
            base_x = lidar_x + distance * math.cos(lidar_yaw + angle)
            base_y = lidar_y + distance * math.sin(lidar_yaw + angle)
            # Then in the map frame, using AMCL's pose
            map_x = robot_x + math.cos(robot_yaw) * base_x - math.sin(robot_yaw) * base_y
            map_y = robot_y + math.sin(robot_yaw) * base_x + math.cos(robot_yaw) * base_y

            col = int((map_x - origin_x) / resolution)
            row = int((map_y - origin_y) / resolution)
            points += 1
            if 0 <= row < info.height and 0 <= col < info.width:
                if self.wall_distance[row, col] * resolution <= FIT_TOLERANCE:
                    hits += 1

        if points < MIN_FIT_POINTS:
            print(f'  Only {points} lidar points, too few to check the pose.')
            return None
        return hits / points

    def pose_verified(self):
        """True if AMCL is confident and its pose fits the map."""
        self.node.refresh_pose()
        confident = self.node.pose_is_good()
        fit = self.scan_fit()
        if fit is None:
            return False
        print(f'  AMCL check: confident={confident}, scan fit {fit * 100:.0f}% '
              f'(need {FIT_THRESHOLD * 100:.0f}%)')
        return confident and fit >= FIT_THRESHOLD

    def reinitialize_amcl(self):
        """Spread AMCL's guesses over the whole map, for when we have no idea where we are."""
        if not self.reinit_client.wait_for_service(timeout_sec=10.0):
            print('  AMCL reinitialize service is not available.')
            return
        future = self.reinit_client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)

    def find_open_direction(self, avoid_behind):
        """Use the lidar to find the most open direction."""
        scan = self.scan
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
        """Turn toward the most open direction and drive up to EXPLORE_DISTANCE forward."""
        angle, clearance = self.find_open_direction(avoid_behind)
        if avoid_behind and clearance < 1.5:
            # Dead end ahead. Going back the way we came is better than nothing.
            angle, clearance = self.find_open_direction(False)
        if angle is None or clearance < 1.0:
            print('  No open direction found.')
            return
        distance = min(EXPLORE_DISTANCE, clearance - WALL_MARGIN)
        print(f'Driving {distance:.1f} m toward open space ({math.degrees(angle):.0f} deg)...')
        if abs(angle) > 0.05:
            if not self.turn(angle):
                print('  The turn was blocked.')
                return
        if not self.node.driveOnHeading(distance, EXPLORE_SPEED, 20):
            print('  Nav2 would not start the drive.')
            return
        if not self.wait_for_task(25):
            print('  The drive stopped early.')

    def localize(self, allow_moving):
        """Find the robot on the map and tell AMCL. Returns True once it is sure."""
        # 1. A tag nearby, turning in place to find one
        if self.turn_and_look(allow_moving, check_map=True):
            return True
        if not allow_moving:
            print('Dry run: not turning or driving to look for tags.')
            return False

        # 2. Maybe the robot was put on the starting spot. The full turn above gave AMCL
        #    a good look around, so check its pose against the map.
        print('Checking the starting pose against the map...')
        if self.pose_verified():
            print('Starting pose checks out.')
            return True

        # 3. Lost. Spread AMCL over the whole map and explore.
        print('Starting pose does not fit the map. Exploring to find where I am...')
        self.reinitialize_amcl()
        passes = 0

        # Turn a full circle before driving. AMCL updates every few degrees of turning,
        # so this gives it a lot of looks without leaving the spot.
        print('Turning a full circle so AMCL can look around...')
        for i in range(4):
            self.turn(math.pi / 2)
        if self.pose_verified():
            passes = 1
            print(f'  AMCL passed the check ({passes}/{FIT_PASSES}).')
        explore_round = 0
        while True:
            explore_round += 1
            self.drive_to_open_space(avoid_behind=explore_round > 1)
            # A tag seen while driving will still fixes the pose.
            if self.pose_verified():
                passes += 1
                print(f'  AMCL passed the check ({passes}/{FIT_PASSES}).')
                if passes >= FIT_PASSES:
                    print('Localized from the lidar (no tag).')
                    return True
            else:
                passes = 0  # has to pass twice in a row, with driving in between
            if explore_round % HELP_EVERY == 0:
                print("I'm lost. Please move me near one of the tour stop signs.")
