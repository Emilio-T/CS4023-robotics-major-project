import math
import itertools
import random
import time
import argparse
import sys
import csv
import os
import socket
import yaml
from dataclasses import dataclass
from datetime import datetime
from enum import Enum
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from irobot_create_msgs.msg import AudioNote, AudioNoteVector
from lifecycle_msgs.srv import GetState
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Empty

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from p2_robot.tag_localizer import TagLocalizer

GOAL_TIMEOUT = 240  # seconds before giving up on a goal

# Localization is "good" when AMCL's spread is at or below these (same as tour_console.py)
POSE_MAX_STD_M = 0.5
POSE_MAX_STD_DEG = 20.0
 
# A tour will not start below this battery fraction (0.0 - 1.0). Tune after timing a real tour.
MIN_TOUR_BATTERY = 0.30
 
# Brute-forcing tour orders is fine for a handful of stops; above this fall back to greedy.
MAX_OPTIMAL_STOPS = 8
 
# Give up on a goal early if Nav2 stops making progress (e.g. stuck turning in a tight spot)
STALL_TIMEOUT = 30.0       # seconds without STALL_MIN_PROGRESS of progress
STALL_MIN_PROGRESS = 0.25  # meters closer to the goal that counts as progress
MAX_RECOVERIES = 3         # give up after Nav2 has run this many recovery behaviors

STOP_PAUSE = .5       # seconds to stand still at a stop before talking
CHATTER_SECONDS = 3.0  # seconds of beeping at each stop
SWAY_ANGLE = math.radians(20)  # how far to turn left and right while talking (0 = stand still)
 
START = 'start'  # key for the robot's starting pose in the leg-length table

# Results
 
class StopOutcome(Enum):
    """What happened when we tried to reach one stop."""
    SUCCEEDED = 'succeeded'
    FAILED = 'failed'        # Nav2 gave up (blocked path, recovery failed, ...)
    CANCELED = 'canceled'    # Canceled by something other than our timeout
    TIMED_OUT = 'timed out'  # We hit GOAL_TIMEOUT and canceled it ourselves
    STALLED = 'stalled'      # We canceled it: no progress, or too many Nav2 recoveries 
    REJECTED = 'rejected'    # Nav2 refused the goal
    SKIPPED = 'skipped'      # Never attempted (no path could be planned)
 
# Process exit code for each outcome. 130 is reserved for Ctrl+C.
EXIT_CODES = {
    StopOutcome.SUCCEEDED: 0,
    StopOutcome.FAILED: 1,
    StopOutcome.CANCELED: 2,
    StopOutcome.TIMED_OUT: 3,
    StopOutcome.REJECTED: 4,
    StopOutcome.SKIPPED: 5,
    StopOutcome.STALLED: 6, 
}
 
@dataclass
class StopRecord:
    """One row of the end-of-tour summary."""
    name: str
    outcome: StopOutcome
    seconds: float = 0.0
    attempts: int = 0

# Stops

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

def build_pose_stamped(pose, frame_id, stamp):
    """Wrap a plain Pose (like the AMCL pose) in a PoseStamped."""
    stamped = PoseStamped()
    stamped.header.frame_id = frame_id
    stamped.header.stamp = stamp
    stamped.pose = pose
    return stamped

def yaw_from_quaternion(q):
    """Heading in radians from a quaternion (same math as your odom callback)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))

def describe_pose(pose):
    """Format a pose for printing, e.g. 'x = 1.00 y = 2.00 yaw = 90 deg'."""
    yaw = math.degrees(yaw_from_quaternion(pose.orientation))
    return f'x = {pose.position.x:.2f} y = {pose.position.y:.2f} yaw = {yaw:.0f} deg'

def wait_until_active(manager, name, timeout=30):
    """Block until a lifecycle node (like /bt_navigator) reports 'active'."""
    client = manager.create_client(GetState, name + '/get_state')
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec = 1.0):
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(manager, future, timeout_sec = 5.0)
                result = future.result()
                if result is not None and result.current_state.label == 'active':
                    return True
            rclpy.spin_once(manager, timeout_sec = 1.0)  # Try again if it was not ready
        return False
    finally:
        manager.destroy_client(client)

def make_note(frequency, seconds):
    """Makes One beep A frequency of 0 is silent"""
    note = AudioNote()
    note.frequency = frequency
    note.max_runtime = Duration(sec = int(seconds), nanosec = int((seconds - int(seconds)) * 1e9))
    return note

def default_on_arrival(stop):
    """Called after each successful stop"""
    print(f"  Arrived at {stop['name']}: {stop.get('presentation_text', '')}")

# Tour Ordering

def tour_length(order, cost, return_to_start = False):
    """Total length of start -> order[0] -> order[1] -> ... (-> start)."""
    legs = [START] + list(order) + ([START] if return_to_start else [])
    return sum(cost[(a, b)] for a, b in zip(legs, legs[1:]))
 
def order_file(nodes, cost=None, return_to_start=False):
    """Keep the order the stops appear in the YAML file."""
    return list(nodes)
 
def order_nearest(nodes, cost, return_to_start=False):
    """Greedy: always drive to the closest remaining stop."""
    remaining = list(nodes)
    order = []
    here = START
    while remaining:
        best = min(remaining, key = lambda stop: cost[(here, stop)])
        remaining.remove(best)
        order.append(best)
        here = best
    return order
 
def order_optimal(nodes, cost, return_to_start=False):
    """Try every order and keep the shortest. Fine for a handful of stops."""
    nodes = list(nodes)
    if len(nodes) > MAX_OPTIMAL_STOPS:
        print(f'More than {MAX_OPTIMAL_STOPS} stops, using nearest-first instead of optimal.')
        return order_nearest(nodes, cost, return_to_start)
    best_order = nodes
    best_total = math.inf
    for perm in itertools.permutations(nodes):
        total = tour_length(perm, cost, return_to_start)
        if total < best_total:
            best_order, best_total = list(perm), total
    return best_order
 
ORDERERS = {'file': order_file, 'nearest': order_nearest, 'optimal': order_optimal}

# Separate tour manager node
class TourManager(BasicNavigator):
    def __init__(self):
        super().__init__(node_name = 'tour_manager')
        self.pose = None
        self.pose_cov = None
        self.pose_count = 0
        self.on_arrival = default_on_arrival
        qos = QoSProfile(depth = 1, reliability = ReliabilityPolicy.RELIABLE, durability = DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, qos)
        self.battery = None  # it reports back as a fraction 0.0 - 1.0
        self.create_subscription(BatteryState, '/battery_state', self.on_battery, qos_profile_sensor_data)
        self.audio_pub = self.create_publisher(AudioNoteVector, '/cmd_audio', 10)

    def on_pose(self, msg):
        self.pose = msg.pose.pose
        self.pose_cov = msg.pose.covariance
        self.pose_count += 1

    def on_battery(self, msg):
        if not math.isnan(msg.percentage):
            self.battery = msg.percentage

    def wait_for_battery(self, timeout = 5.0):
        """Spin until a battery reading arrives; return it, or None on timeout."""
        deadline = time.monotonic() + timeout
        while self.battery is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.battery

    def wait_for_pose(self, timeout = 5.0):
        """Spin until a pose arrives; return it, or None on timeout."""
        deadline = time.monotonic() + timeout
        while self.pose is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.pose

    def refresh_pose(self, timeout = 5.0):
        """Ask AMCL for a fresh pose (it may be quiet while the robot is still).
        Returns True if a new pose arrived. Best effort: never raises."""
        client = self.create_client(Empty, '/request_nomotion_update')
        try:
            if not client.wait_for_service(timeout_sec=2.0):
                return False
            before = self.pose_count
            future = client.call_async(Empty.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
            deadline = time.monotonic() + timeout
            while self.pose_count <= before and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
            return self.pose_count > before
        finally:
            self.destroy_client(client)

    def pose_spread(self):
        """Return (x_std m, y_std m, yaw_std deg) from the latest AMCL pose, or None."""
        if self.pose_cov is None:
            return None
        cov = self.pose_cov
        return (math.sqrt(max(0.0, cov[0])),
                math.sqrt(max(0.0, cov[7])),
                math.degrees(math.sqrt(max(0.0, cov[35]))))

    def pose_is_good(self):
        """True if AMCL is confident about where the robot is."""
        spread = self.pose_spread()
        if spread is None:
            return False
        x_std, y_std, yaw_std = spread
        return (x_std <= POSE_MAX_STD_M and y_std <= POSE_MAX_STD_M
                and yaw_std <= POSE_MAX_STD_DEG)

    def wait(self, seconds):
        """Stand still for this many seconds"""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec = 0.1)

    def chatter(self, seconds = CHATTER_SECONDS):
        """Series of random beeps to simulate talking"""
        notes = []
        used = 0.0
        while used < seconds:
            choice = random.random()
            if choice < 0.55:
                length = random.uniform(0.04, 0.12)
                notes.append(make_note(random.randint(700, 2200), length))
            elif choice < 0.80:
                start = random.randint(600, 1600)
                step = random.choice([80, -80])
                length = 0.0
                for i in range(6):
                    notes.append(make_note(start + i * step, 0.03))
                    length += 0.03
            else:
                # a pause between beeps
                length = random.uniform(0.1, 0.3)
                notes.append(make_note(0, length))
            used += length

        msg = AudioNoteVector()
        msg.append = False
        msg.notes = notes
        self.audio_pub.publish(msg)
        self.sway(used)

    def sway(self, seconds):
        """Turn a little left and right for about this many seconds, ending facing the
        same way it started."""
        if SWAY_ANGLE == 0:
            self.wait(seconds)
            return
        end = time.monotonic() + seconds
        direction = 1
        while time.monotonic() < end:
            for angle in (direction * SWAY_ANGLE, -direction * SWAY_ANGLE):
                if not self.spin(angle, 5):
                    self.wait(end - time.monotonic())
                    return
                while not self.isTaskComplete():
                    pass
            direction = -direction

    def go_to(self, goal, timeout = GOAL_TIMEOUT, stall_timeout = STALL_TIMEOUT, max_recoveries = MAX_RECOVERIES):
        """Send a goal, print progress, and return Nav2's TaskResult."""
        if not self.goToPose(goal):
            print('Nav2 rejected the goal.')
            return StopOutcome.REJECTED

        start = last_report = last_progress = time.monotonic()
        best_distance = math.inf
        timed_out = stalled = False
        try:
            while not self.isTaskComplete():  # This call also waits ~0.1 s, so no sleep
                now = time.monotonic()
                feedback = self.getFeedback()
                if feedback:
                    if now - last_report > 2.0:
                        print(f'  {feedback.distance_remaining:.1f} m to go')
                        last_report = now
                    if feedback.distance_remaining < best_distance - STALL_MIN_PROGRESS:
                        best_distance = feedback.distance_remaining
                        last_progress = now
                    if not (timed_out or stalled):
                        if now - last_progress > stall_timeout:
                            print(f'No progress for {stall_timeout:.0f} s, cancelling.')
                            self.cancelTask()
                            stalled = True
                        elif feedback.number_of_recoveries >= max_recoveries:
                            print(f'Nav2 needed {feedback.number_of_recoveries} recoveries, cancelling.')
                            self.cancelTask()
                            stalled = True
                if not (timed_out or stalled) and now - start > timeout:
                    print('Timed out, cancelling.')
                    self.cancelTask()
                    timed_out = True
        except KeyboardInterrupt:
            self.cancelTask()  # Do not leave Nav2 driving after Ctrl+C
            raise
 
        result = self.getResult()
        if stalled:
            return StopOutcome.STALLED
        if timed_out:
            return StopOutcome.TIMED_OUT
        if result == TaskResult.SUCCEEDED:
            return StopOutcome.SUCCEEDED
        if result == TaskResult.CANCELED:
            return StopOutcome.CANCELED
        return StopOutcome.FAILED

    def plan_length(self, start, goal):
        """Length in meters of Nav2's planned path from start to goal, or math.inf
        if no path could be planned. Plans only; the robot does not move."""
        try:
            path = self.getPath(start, goal, use_start=True)
        except Exception as error:  # Nav2 / action errors should not crash a dry run
            print(f'  Path planning error: {error}')
            return math.inf
        if path is None or not path.poses:
            return math.inf
        poses = path.poses
        return sum(math.hypot(b.pose.position.x - a.pose.position.x,
                              b.pose.position.y - a.pose.position.y)
                   for a, b in zip(poses, poses[1:]))

    def compute_costs(self, stops, frame_id):
        """Plan every leg (robot -> stop and stop -> stop) and return the cost table."""
        stamp = self.get_clock().now().to_msg()
        starts = {START: build_pose_stamped(self.pose, frame_id, stamp)}
        for i, stop in enumerate(stops):
            starts[i] = build_goal(stop, frame_id, stamp)
 
        cost = {}
        for a, start in starts.items():
            for b in range(len(stops)):
                if a == b:
                    cost[(a, b)] = 0.0
                else:
                    cost[(a, b)] = self.plan_length(start, starts[b])
            cost[(a, START)] = 0.0 if a == START else self.plan_length(start, starts[START])
        return cost

    def plan_tour(self, stops, frame_id, method = 'optimal', return_to_start = False):
        """Pick a visiting order. Returns (order, skipped, cost) where order and
        skipped are lists of stop indices. Stops with no planned path from the
        robot are skipped."""
        print(f'Planning legs between {len(stops)} stops...')
        cost = self.compute_costs(stops, frame_id)
        reachable = [i for i in range(len(stops)) if math.isfinite(cost[(START, i)])]
        skipped = [i for i in range(len(stops)) if i not in reachable]
        order = ORDERERS[method](reachable, cost, return_to_start)
        return order, skipped, cost
 
    def run_tour(self, stops, frame_id, order, skipped = (), retries = 1, return_to_start = False):
        """Drive the stops in 'order'. A failed stop is retried, then skipped, so
        one bad stop does not end the tour. Returns a list of StopRecord."""
        records = [StopRecord(stops[i]['name'], StopOutcome.SKIPPED) for i in skipped]
        home = build_pose_stamped(self.pose, frame_id, self.get_clock().now().to_msg())
 
        for number, index in enumerate(order, start=1):
            stop = stops[index]
            print(f"[{number}/{len(order)}] Going to '{stop['name']}'")
            record = StopRecord(stop['name'], StopOutcome.FAILED)
            began = time.monotonic()
            for attempt in range(1, retries + 2):
                record.attempts = attempt
                goal = build_goal(stop, frame_id, self.get_clock().now().to_msg())
                record.outcome = self.go_to(goal)
                print(f"  {stop['name']}: {record.outcome.value}")
                if record.outcome == StopOutcome.SUCCEEDED:
                    break
                # Retrying a goal Nav2 rejected or someone canceled will not help
                if record.outcome in (StopOutcome.REJECTED, StopOutcome.CANCELED, StopOutcome.STALLED):
                    break
                if attempt <= retries:
                    print(f'  Retrying ({attempt}/{retries})...')
            record.seconds = time.monotonic() - began
            records.append(record)
            if record.outcome == StopOutcome.SUCCEEDED:
                self.on_arrival(stop)
 
        if return_to_start:
            print('Returning to start')
            began = time.monotonic()
            outcome = self.go_to(home)
            print(f'  Return: {outcome.value}')
            records.append(StopRecord('(return to start)', outcome, time.monotonic() - began, 1))
        return records
 
def print_summary(records):
    """Print one line per stop."""
    print('\nTour summary:')
    for record in records:
        tries = f'{record.attempts} attempt(s), ' if record.attempts else ''
        print(f'  {record.name:<30} {record.outcome.value:<10} ({tries}{record.seconds:.0f} s)')
    done = sum(1 for r in records if r.outcome == StopOutcome.SUCCEEDED)
    print(f'{done}/{len(records)} succeeded.')

def robot_name():
    """Return the turtle's name"""
    for entry in os.environ.get('ROS_DISCOVERY_SERVER', '').split(';'):
        if entry:
            ip = entry.split(':')[0]
            try:
                return socket.gethostbyaddr(ip)[0].split('.')[0]
            except OSError:
                return ip.replace('.', '-')
    return 'turtlebot'

def results_folder():
    """The results folder at the top of the repo, or ./results."""
    for folder in Path(__file__).resolve().parents:
        if (folder / '.git').exists():
            return folder / 'results'
    return Path.cwd() / 'results'

def save_results(run_type, started, records, battery, localize_seconds):
    """Write one CSV row per stop to results/<robot>_<run_type>_<date>_<time>.csv."""
    folder = results_folder()
    path = folder / f'{robot_name()}_{run_type}_{started:%Y-%m-%d_%H-%M-%S}.csv'
    battery_percent = '' if battery is None else round(battery * 100)
    try:
        folder.mkdir(parents = True, exist_ok = True)
        with open(path, 'w', newline = '') as file:
            writer = csv.writer(file)
            writer.writerow(['robot', 'run_type', 'started', 'battery_percent', 'localize_seconds',
                             'stop_number', 'stop', 'outcome', 'attempts', 'seconds'])
            for number, record in enumerate(records, start = 1):
                writer.writerow([robot_name(), run_type, f'{started:%Y-%m-%d %H:%M:%S}', battery_percent,
                                 round(localize_seconds, 1), number, record.name,
                                 record.outcome.value, record.attempts, round(record.seconds, 1)])
        print(f'Results saved to {path}')
    except OSError as error:
        print(f'Could not save results: {error}')

def main():
    # Optional path argument lets you run this without building the workspace
    parser = argparse.ArgumentParser()
    parser.add_argument('stop', nargs='?', help='stop name, e.g. "Back door"')
    parser.add_argument('--config', type=Path, help='path to tour_stops.yaml')
    parser.add_argument('--send', action='store_true', help='actually drive to the stop (default is a dry run)')
    parser.add_argument('--x', type=float, help='map-frame X coordinate for a custom goal')
    parser.add_argument('--y', type=float, help='map-frame Y coordinate for a custom goal')   
    parser.add_argument('--list', action='store_true', help='print the stops and exit')
    parser.add_argument('--tour', action='store_true', help='visit every stop instead of one')
    parser.add_argument('--order', choices=sorted(ORDERERS), default='optimal',
                        help='tour order: file (YAML order), nearest (greedy), optimal (shortest total)')
    parser.add_argument('--return-to-start', action='store_true', help='drive back to the starting pose at the end of a tour')
    parser.add_argument('--retries', type=int, default=1, help='extra attempts for a failed stop during a tour')
    parser.add_argument('--skip-battery-check', action='store_true', help='start a tour without a battery reading')
    args = parser.parse_args()
    has_coordinates = args.x is not None and args.y is not None

    if args.tour and args.stop:
        parser.error('use either a stop name or --tour, not both')

    if args.send and not (args.stop or args.tour or (args.x and args.y)):
        parser.error('--send needs a stop name or --tour')

    config_path = args.config or (Path(get_package_share_directory('p2_robot')) / 'config' / 'tour_stops.yaml')

    frame_id, stops = load_stops(config_path)
    print(f'Loaded {len(stops)} stops in frame "{frame_id}":')
    if args.list:
        for number, stop in enumerate(stops, start=1):
            print(f"  {number}. {stop['name']}")
        return 0

    # Resolve the stop before touching ROS, so a typo fails fast
    stop = None
    if args.stop:
        stop = find_stop(stops, args.stop)
        if stop is None:
            names = ', '.join(s['name'] for s in stops)
            print(f'No stop named "{args.stop}". Choose from: {names}')
            return 1

    started = datetime.now()
    rclpy.init(signal_handler_options = SignalHandlerOptions.NO)
    manager = TourManager()
    try:
        # Make sure localization and Nav2 are both running
        for node_name in ('/amcl', '/bt_navigator'):
            if not wait_until_active(manager, node_name):
                print(f'{node_name} is not active. Is Nav2 running?')
                return 1
            print(f'{node_name}: active')

        # Battery check before a tour drives anywhere
        if args.tour and args.send and not args.skip_battery_check:
            battery = manager.wait_for_battery()
            if battery is None:
                print('No /battery_state received. Use --skip-battery-check to start anyway.')
                return 1
            print(f'Battery: {battery * 100:.0f}%')
            if battery < MIN_TOUR_BATTERY:
                print(f'Battery is below {MIN_TOUR_BATTERY * 100:.0f}%. Charge the robot before a tour.')
                return 1

        # Find where the robot is: a tag if one is in view, otherwise the starting pose if
        # it fits the map, otherwise explore until one of those works.
        localizer = TagLocalizer(manager, config_path)
        localize_start = time.monotonic()
        localizer.localize(allow_moving = args.send)
        localize_seconds = time.monotonic() - localize_start

        # Obstacles the lidar drew while the pose was still wrong are in the wrong places.
       	# Clear them so the tour is planned on a clean costmap.
        manager.clearAllCostmaps()

        # At each stop, use that stop's tag to fix any drift
        def arrive(stop):
            default_on_arrival(stop)
            localizer.check_at_stop()
            manager.wait(STOP_PAUSE)
            manager.chatter(CHATTER_SECONDS)
        manager.on_arrival = arrive

        # Get the robot's current predicted position
        pose = manager.wait_for_pose()
        if pose is None:
            print('No /amcl_pose received. Set a pose estimate in RViz.')
            return 1
        if manager.refresh_pose():
            pose = manager.pose
        print(f'Robot pose: {describe_pose(pose)}')

        # Localization check. Only a real tour refuses to start on a bad pose.
        x_std, y_std, yaw_std = manager.pose_spread()
        print(f'AMCL spread: x {x_std:.2f} m, y {y_std:.2f} m, heading {yaw_std:.1f} deg')
        pose_ok = manager.pose_is_good()
        if not pose_ok:
            print('Warning: AMCL is not confident about the robot pose.')
        # Build and navigate to a custom map-selected coordinate
        if has_coordinates:
            goal = PoseStamped()
            goal.header.frame_id = frame_id
            goal.header.stamp = manager.get_clock().now().to_msg()

            goal.pose.position.x = args.x
            goal.pose.position.y = args.y
            goal.pose.position.z = 0.0

            # Keep the robot's current heading at the destination
            goal.pose.orientation.x = pose.orientation.x
            goal.pose.orientation.y = pose.orientation.y
            goal.pose.orientation.z = pose.orientation.z
            goal.pose.orientation.w = pose.orientation.w

            print(f'Summon goal: x = {args.x:.2f}, y = {args.y:.2f}')

            start = build_pose_stamped(
                pose, frame_id, manager.get_clock().now().to_msg()
            )
            length = manager.plan_length(start, goal)

            if math.isfinite(length):
                print(f'Planned path: {length:.1f} m')
            else:
                print('Nav2 could not plan a path to this location.')
                return 1

            if not args.send:
                print('(dry run: add --send to drive there)')
                return 0

            began = time.monotonic()
            outcome = manager.go_to(goal)
            print(f'Summon result: {outcome.name}')

            record = StopRecord(
                'Summon location', outcome, time.monotonic() - began, 1
            )
            save_results('summon', started, [record], manager.battery, localize_seconds)
            return EXIT_CODES[outcome]

        # Build the goal for the requested stop
        if stop is not None:
            goal = build_goal(stop, frame_id, manager.get_clock().now().to_msg())
            print(f"Goal '{stop['name']}': {describe_pose(goal.pose)} in frame '{goal.header.frame_id}'")
            

            start = build_pose_stamped(pose, frame_id, manager.get_clock().now().to_msg())
            length = manager.plan_length(start, goal)
            if math.isfinite(length):
                print(f'Planned path: {length:.1f} m')
            else:
                print('Nav2 could not plan a path to this stop.')

            if not args.send:
                print('(dry run: add --send to drive there)')
                return 0
            
            began = time.monotonic()
            outcome = manager.go_to(goal)
            print(f'Result: {outcome.name}')
            # Do not include talking/stop time in the final CSVs
            record = StopRecord(stop['name'], outcome, time.monotonic() - began, 1)
            if outcome == StopOutcome.SUCCEEDED:
                manager.on_arrival(stop)
            save_results('guide', started, [record], manager.battery, localize_seconds)
            return EXIT_CODES[outcome]

        if args.tour:
            order, skipped, cost = manager.plan_tour(stops, frame_id, args.order, args.return_to_start)
            for index in skipped:
                print(f"No path to '{stops[index]['name']}', it will be skipped.")
            if not order:
                print('No reachable stops. Is the Nav2 costmap up and the pose estimate correct?')
                return 1
 
            # Show the plan: leg lengths in visiting order
            print(f'\nTour order ({args.order}):')
            here = START
            for number, index in enumerate(order, start = 1):
                print(f"  {number}. {stops[index]['name']} ({cost[(here, index)]:.1f} m)")
                here = index
            if args.return_to_start:
                print(f'  back to start ({cost[(here, START)]:.1f} m)')
            print(f'Total: {tour_length(order, cost, args.return_to_start):.1f} m')

            if not args.send:
                print('(dry run: nothing sent, add --send to drive the tour)')
                return 0
            if not pose_ok:
                print('Not starting the tour: set a better pose estimate in RViz first.')
                return 1
 
            records = manager.run_tour(stops, frame_id, order, skipped,
                                       args.retries, args.return_to_start)
            print_summary(records)
            save_results('tour', started, records, manager.battery, localize_seconds)
            return 0 if all(r.outcome == StopOutcome.SUCCEEDED for r in records) else 1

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
