# Nav2 plans the route and sends its commands to /cmd_vel_nav2. The controller
# runs these behaviors in priority order every tick and the first one that
# returns a command drives the robot. FollowNav2 is last, so Nav2 drives unless
# something more urgent takes over.

import math 
import random
from dataclasses import dataclass

# Constants
FOOT = 0.3048 #meters
ROBOT_RADIUS = 0.17 #meters
OBSTACLE_DISTANCE = ROBOT_RADIUS + FOOT
ESCAPE_TURN_SPEED = 0.4     # rad/s
AVOID_TURN_SPEED = 0.3      # rad/s
ESCAPE_TURN_MIN = math.radians(150.0)
ESCAPE_TURN_MAX = math.radians(210.0)
LIDAR_YAW_OFFSET = math.radians(90.0)

BUMP_HALT_TIME = 0.5 # s the robot stays halted after a bump
TELEOP_TIMEOUT = 0.5 # s before a keyboard command goes stale
NAV2_TIMEOUT = 0.3 # s before a Nav2 command goes stale
STUCK_TIME = 6.0 # s Nav2 can try to drive without the robot moving before we call it stuck
STUCK_DISTANCE = 0.05 # m the robot has to move to count as making progress
STEP_AWAY_DISTANCE = 0.25 # m to drive forward after an escape or avoid turn
STEP_AWAY_SPEED = 0.10 # m/s
SYMMETRY_TOLERANCE = 0.20 # m, left/right difference for "symmetric"
AVOID_DISTANCE = 0.35 # m, asymmetric avoid only triggers this close
AVOID_RELEASE_MARGIN = 0.15 # m, once avoiding, keep going until the clearance is this much past AVOID_DISTANCE
AVOID_MAX_TIME = 3.0 # s, longest a single avoid turn can last
TICK_DT = 0.05 # s, control loop period (20 Hz)

@dataclass
class Command:
    # What the behavior wants the robot to do right now

    linear: float = 0.0 # Forward speed in m/s
    angular: float = 0.0 # Turn rate in rad/s
    message: str = '' # Optional text for logging purposes

#LiDAR
def get_average_range(scan, start_angle, end_angle):
    if scan is None:
        return math.inf

    offset = LIDAR_YAW_OFFSET

    values = []
    angle = scan.angle_min

    for r in scan.ranges:
        robot_angle = math.atan2(math.sin(angle + offset), math.cos(angle + offset))
        if start_angle <= robot_angle <= end_angle:
            if (
                math.isfinite(r)
                and r >= scan.range_min
                and r <= scan.range_max
            ):
                values.append(r)
        angle += scan.angle_increment
    if not values:
        return math.inf
    return sum(values) / len(values)

def get_min_range(scan, start_angle, end_angle):
    """Closest lidar reading between two robot angles, or inf if none.
    Use the closest reading instead of the average for the sectors because thin
    objects like chair legs only hit a few beams."""
    if scan is None:
        return math.inf

    offset = LIDAR_YAW_OFFSET

    closest = math.inf
    angle = scan.angle_min

    for r in scan.ranges:
        robot_angle = math.atan2(math.sin(angle + offset), math.cos(angle + offset))
        if start_angle <= robot_angle <= end_angle:
            if (
                math.isfinite(r)
                and r >= scan.range_min
                and r <= scan.range_max
            ):
                closest = min(closest, r)
        angle += scan.angle_increment
    return closest


class RobotState:

    def __init__(self):
        self.now = 0.0
        
        # Sensor states
        self.scan = None
        self.last_contact_time = None
        
        # Keyboard states
        self.teleop = None
        self.last_teleop_time = None

        # Nav2 states - /cmd_vel_nav2
        self.nav2_cmd = None
        self.last_nav2_time = None
        self.nav2_navigating = False # True while Nav2 is working on a goal

        # Movement states (from /odom), used to tell if the robot is stuck
        self.x = None
        self.y = None
        self.progress_x = None    # where the robot was the last time it made progress
        self.progress_y = None
        self.progress_time = 0.0
        self.stuck = False

        self.left = self.center = self.right = math.inf 
  
    def update_sectors(self):
        self.left = get_min_range(self.scan, math.radians(20), math.radians(60))
        self.center = get_min_range(self.scan, math.radians(-15), math.radians(15))
        self.right = get_min_range(self.scan, math.radians(-60), math.radians(-20))

    def nav2_active(self):
        """True if Nav2 sent a command recently, meaning it is trying to drive."""
        if self.nav2_cmd is None or self.last_nav2_time is None:
            return False
        return self.now - self.last_nav2_time < NAV2_TIMEOUT

    def update_position(self, x, y):
        """Store the odom position. Moving far enough counts as progress."""
        self.x = x
        self.y = y
        if self.progress_x is None:
            self.reset_progress()
            return
        moved = math.sqrt((x - self.progress_x) ** 2 + (y - self.progress_y) ** 2)
        if moved > STUCK_DISTANCE:
            self.reset_progress()

    def reset_progress(self):
        """Start the stuck timer over from where the robot is now."""
        self.progress_x = self.x
        self.progress_y = self.y
        self.progress_time = self.now

    def update_stuck(self):
        """Stuck = Nav2 has had a goal for STUCK_TIME without the robot moving."""
        if self.x is None:
            self.stuck = False
            return
        if not self.nav2_navigating:
            self.reset_progress()
        self.stuck = self.now - self.progress_time > STUCK_TIME


def step_forward(state, remaining):
    """One tick of driving forward out of a tight spot after an escape or avoid turn."""
    if state.center < OBSTACLE_DISTANCE:
        state.reset_progress()
        return 0.0, Command(message = 'front blocked, not stepping forward')

    # Decrement by how far it should have moved
    remaining -= STEP_AWAY_SPEED * TICK_DT

    if remaining <= 0.0:
        state.reset_progress() # Give Nav2 a fresh STUCK_TIME from the new spot
        return 0.0, Command(message = 'stepped forward')

    return remaining, Command(STEP_AWAY_SPEED, 0.0)


class Behavior:
    # Base class for behaviors. Subclasses implement the behavior.
    name = 'behavior'

    def step(self, state):
        raise NotImplementedError


class BumperHalt(Behavior):
    # Prio 1: halt if any bump occurs.
    name = 'bumper_halt'

    def step(self, state):
        if state.last_contact_time is None:
            return None
        if state.now - state.last_contact_time < BUMP_HALT_TIME:
            return Command() # Send empty command to halt actions.
        
        return None # If no bumper hit, there should be no command.

class NoScanHalt(Behavior):
    """Stay stopped until the first LiDAR scan arrives."""
 
    name = 'waiting_for_scan'
 
    def step(self, state):
        if state.scan is None:
            return Command(message='waiting for /scan')
        return None

class KeyboardOverride(Behavior):
    # Prio 2: Keyboard
    name = 'keyboard'

    def step(self, state):
        if state.teleop is None or state.last_teleop_time is None:
            return None

        if state.now - state.last_teleop_time < TELEOP_TIMEOUT:
            return Command(state.teleop[0], state.teleop[1])

        return None # If keyboard isnt pressed, there should be no command.

class SymmetricEscape(Behavior):
    # Prio 3: Symmetric escape
    name = 'symmetric_escape'
    
    def __init__(self, rng = None):
        self.rng = rng or random.Random() # Uses the number if given, otherwise random
        self.escaping = False
        self.escape_remaining = 0.0
        self.escape_direction = 1.0
        self.step_remaining = 0.0 # m left to drive forward after the turn
    
    def triggered(self, state):
        if not state.stuck: # Let Nav2 handle it unless it is stuck
            return False
        if state.center > OBSTACLE_DISTANCE:
            return False
        if math.isinf(state.left) or math.isinf(state.right):
            return False

        return abs(state.left - state.right) < SYMMETRY_TOLERANCE
    
    def step(self, state):
        if self.step_remaining > 0.0: # Turned around, now drive forward a little
            self.step_remaining, cmd = step_forward(state, self.step_remaining)
            return cmd

        message = '' # Blank message as a placeholder

        if not self.escaping:
            if not self.triggered(state): # Not escaping and doesnt need to escape
                return None

            # If we are here, we need to start escaping
            self.escaping = True
            self.escape_remaining = self.rng.uniform(
                ESCAPE_TURN_MIN,
                ESCAPE_TURN_MAX
            )

            self.escape_direction = self.rng.choice(
                [-1.0,1.0]
            )

            # Log message for understanding the escape
            message = (f'symmetric obstacle -> escape '
                       f'(L={state.left:.2f} C={state.center:.2f} '
                       f'R={state.right:.2f})')

        # Decrement the escape by how far it should have moved
        self.escape_remaining -= ESCAPE_TURN_SPEED * TICK_DT
        
        if self.escape_remaining <= 0.0: # End the escape
            self.escaping = False    
            state.reset_progress() # Give Nav2 a fresh STUCK_TIME to find a new route
            self.step_remaining = STEP_AWAY_DISTANCE # Then drive out of the tight spot

            return Command(message = 'escape complete')

        # Send the escape command
        return Command(0.0, self.escape_direction * ESCAPE_TURN_SPEED, message = message)

class AsymmetricAvoid(Behavior):
    # Prio 4: Asymmetric escape
    name = 'asymmetric_avoid'

    def __init__(self):
        self.avoiding = False
        self.started = 0.0 # when the current avoid turn began
        self.step_remaining = 0.0 # m left to drive forward after the turn

    def step(self, state):
        if self.step_remaining > 0.0: # Turned away, now drive forward a little
            self.step_remaining, cmd = step_forward(state, self.step_remaining)
            return cmd

        if not self.triggered(state):
            if self.avoiding: # Just finished turning away
                self.avoiding = False
                state.reset_progress() # Give Nav2 a fresh STUCK_TIME to find a new route
                self.step_remaining = STEP_AWAY_DISTANCE # Then drive out of the tight spot
                return Command(message = 'avoid complete')
            return None

        if not self.avoiding:
            self.avoiding = True
            self.started = state.now
        turn = AVOID_TURN_SPEED

        # Send the command to turn
        return Command(0.0, -turn if state.left < state.right else turn)

    def triggered(self, state):
        if not self.avoiding and not state.stuck: # Let Nav2 handle it unless it is stuck
            return False
        if self.avoiding and state.now - self.started > AVOID_MAX_TIME:
            return False # Never spin for long, hand back to Nav2
        limit = AVOID_DISTANCE
        if self.avoiding:
            limit += AVOID_RELEASE_MARGIN
        if min(state.left, state.center, state.right) > OBSTACLE_DISTANCE:
            return False
        if abs(state.left-state.right) < SYMMETRY_TOLERANCE:
            return False
        return True

class FollowNav2(Behavior):
    # Prio 5: Follow Nav2's plan when nothing more urgent is happening
    name = 'follow_nav2'

    def step(self, state):
        if not state.nav2_active():
            return None # Nothing fresh from Nav2, so the robot stays stopped
        return Command(state.nav2_cmd[0], state.nav2_cmd[1])

def default_behaviors(rng = None):
    # The priority list of the behaviors
    return [
        BumperHalt(),
        NoScanHalt(),
        KeyboardOverride(),
        SymmetricEscape(rng),
        AsymmetricAvoid(),
        FollowNav2(),
    ]