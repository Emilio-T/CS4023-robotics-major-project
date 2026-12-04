import math 
import random
from dataclasses import dataclass

# Constants
FOOT = 0.3048 #meters
ROBOT_RADIUS = 0.17 #meters
OBSTACLE_DISTANCE = ROBOT_RADIUS + FOOT
DRIVE_SPEED = 0.10          # m/s
ESCAPE_TURN_SPEED = 0.4     # rad/s
AVOID_TURN_SPEED = 0.3      # rad/s
RANDOM_TURN_SPEED = 0.3     # rad/s
RANDOM_TURN_ANGLE = math.radians(15.0)
ESCAPE_TURN_MIN = math.radians(150.0)
ESCAPE_TURN_MAX = math.radians(210.0)
LIDAR_YAW_OFFSET = math.radians(90.0)
LIDAR_X_OFFSET = -0.04

BUMP_HALT_TIME = 0.5 # s the robot stays halted after a bump
TELEOP_TIMEOUT = 0.5 # s before a keyboard command goes stale
SYMMETRY_TOLERANCE = 0.20 # m, left/right difference for "symmetric"
TICK_DT = 0.05 # s, control loop period (20 Hz)

@dataclass
class Command:
    # What the behavior wants the robot to do right now

    linear: float = 0.0 # Forward speed in m/s
    angular: float = 0.0 # Turn rate in rad/s
    driving: bool = False # True only when the robot is drivng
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


class RobotState:

    def __init__(self):
        self.now = 0.0
        
        # Sensor states
        self.scan = None
        self.last_contact_time = None
        
        # Keyboard states
        self.teleop = None
        self.last_teleop_time = None

        # Movement states
        self.distance_since_turn = 0.0
        self.driving = False
        self.left = self.center = self.right = math.inf 
  
    def update_sectors(self):
        self.left = get_average_range(self.scan, math.radians(20), math.radians(60))
        self.center = get_average_range(self.scan, math.radians(-15), math.radians(15))
        self.right = get_average_range(self.scan, math.radians(-60), math.radians(-20))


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
    
    def triggered(self, state):
        if state.center > OBSTACLE_DISTANCE:
            return False
        if math.isinf(state.left) or math.isinf(state.right):
            return False

        return abs(state.left - state.right) < SYMMETRY_TOLERANCE
    
    def step(self, state):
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
            state.distance_since_turn = 0.0

            return Command(message = 'escape complete')

        # Send the escape command
        return Command(0.0, self.escape_direction * ESCAPE_TURN_SPEED, message = message)

class AsymmetricAvoid(Behavior):
    # Prio 4: Asymmetric escape
    name = 'asymmetric_avoid'

    def step(self, state):
        if min(state.left, state.center, state.right) > OBSTACLE_DISTANCE:
            return None
        if abs(state.left-state.right) < SYMMETRY_TOLERANCE:
            return None
        
        turn = AVOID_TURN_SPEED

        # Send the command to turn
        return Command(0.0, -turn if state.left < state.right else turn)

class RandomTurn(Behavior):
    # Prio 5: Random turn. Not used in anything besides mapping mode.
    name = 'random_turn'

    def __init__(self, rng = None):
        self.rng = rng or random.Random() # Uses the number if given, otherwise random
        self.random_turning = False
        self.random_turn_remaining = 0.0
        self.random_turn_direction = 1.0

    def step(self, state):
        if not self.random_turning:
            if state.distance_since_turn < FOOT: # Doesnt need to turn yet
                return None
            angle = self.rng.uniform(-RANDOM_TURN_ANGLE, RANDOM_TURN_ANGLE)
            self.random_turn_remaining = abs(angle)
            if angle >= 0:
                self.random_turn_direction = 1.0
            else:
                self.random_turn_direction = -1.0
            self.random_turning = True      
            state.distance_since_turn = 0.0

        # Decrement the turn by how far it should have moved
        self.random_turn_remaining -= RANDOM_TURN_SPEED * TICK_DT
        
        if self.random_turn_remaining <= 0.0: # End the turn
            self.random_turning = False    

            return Command()

        # Send the escape command
        return Command(0.0, self.random_turn_direction * RANDOM_TURN_SPEED)

    
class DriveForward(Behavior):
    # Prio 6: Drive forward if doing nothing esle
    name = 'drive_forward'

    def step(self, state):
        return Command(DRIVE_SPEED, 0.0, driving = True)

def default_behaviors(rng = None):
    # The priority list of the behaviors
    return [
        BumperHalt(),
        NoScanHalt(),
        KeyboardOverride(),
        SymmetricEscape(rng),
        AsymmetricAvoid(),
        RandomTurn(rng),
        DriveForward(),
    ]