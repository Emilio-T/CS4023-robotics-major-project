#!/usr/bin/env python3
import math 
import random
import rclpy
import array
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, DurabilityPolicy, QoSProfile

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
from nav_msgs.msg import Odometry, OccupancyGrid

from p2_robot.mapper import OccupancyGridMapper

class RobotController(Node):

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

    def __init__(self):
        super().__init__('robot_controller')
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.hazard_sub = self.create_subscription(HazardDetectionVector, '/hazard_detection', self.hazard_callback, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.teleop_sub = self.create_subscription(TwistStamped, '/teleop_cmd_vel', self.teleop_callback, 10)
        self.random_turning=False
        self.random_turn_remaining = 0.0
        self.random_turn_direction = 1.0
        
        self.timer = self.create_timer(0.05, self.control_loop)
        
        #sensor states
        self.scan = None
        self.bumper_pressed = False
        self.last_contact_time = None
        
        #movement states
        self.distance_since_turn = 0.0
        self.last_speed = 0.0
        self.last_x = None    
        self.last_y = None
  
        #escape behavior states
        self.escaping = False
        self.escape_remaining = 0.0
        self.escape_direction = 1.0

        #Timing
        self.last_time = self.get_clock().now()

        # Keyboard states
        self.teleop_twist = None
        self.last_teleop_time = None
        self.TELEOP_TIMEOUT = 0.5

        # Mapping

        self.yaw = 0.0
        self.last_turn_time = None
        self.MAP_SETTLE_TIME = 0.5
        self.mapper = OccupancyGridMapper()
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.map_timer = self.create_timer(1.0, self.publish_map)

        #rng
        self.random = random.Random()
        self.get_logger().info('Robot Controller Started')
  
    def publish_cmd(self, linear=0.0, angular=0.0):
        """Publish a velocity command as a stamped twist."""
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        cmd.twist.linear.x = linear
        cmd.twist.angular.z = angular
        self.cmd_pub.publish(cmd)
        if abs(angular) > 0.05:
            self.last_turn_time = self.get_clock().now()
  
    def scan_callback(self, msg):
        """Store the latest scan and add it to the map."""
        self.scan = msg
        if self.last_x is not None and self.done_turning():
            self.mapper.update(self.last_x, self.last_y, self.yaw, msg,
                               self.LIDAR_YAW_OFFSET, self.LIDAR_X_OFFSET)

    def hazard_callback(self, msg):
        """Record the time of the latest bump."""
        for detection in msg.detections:
            if detection.type == HazardDetection.BUMP:
                self.last_contact_time = self.get_clock().now()
                return

    def odom_callback(self, msg):
        """Track position, heading, and distance driven."""
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if self.last_x is not None and self.last_y is not None:
            dx = x - self.last_x
            dy = y - self.last_y
            distance = math.sqrt(dx * dx + dy * dy)
            if self.last_speed > 0.0:
                self.distance_since_turn += distance

        self.last_x = x
        self.last_y = y

  
    #Control loop
    def control_loop(self):
        """
        Priority-based reactive controller.
        
        Priority:
  
        1.Collision
        2.Keyboard Input
        3.Symmetric obstacle escape
        4.Asymmetric obstacle Avoidance
        5.Random 15 degree turn
        6.Drive forward
          """
        dt = self.update_time()
  
        #Prio 1: halt
        if self.last_contact_time is not None:
            age = (self.get_clock().now() - self.last_contact_time).nanoseconds / 1e9
            if age < 0.5:
                self.halt()
                self.get_logger().info('halted: bumper', throttle_duration_sec=1.0)
                return

        if self.scan is None:
            self.get_logger().warn('Waiting for /scan...', throttle_duration_sec=2.0)
            self.halt()
            return

        #Prio 2: Keyboard
        if self.keyboard_command_available():
            self.keyboard_control()
            return

        #prio 3: Symmetric escape
        if self.escaping:
            self.get_logger().info('escaping', throttle_duration_sec=1.0)
            self.escape_obstacle()
            return

        if self.symmetric_obstacle_detected():
            left, center, right = self.read_sectors()
            self.get_logger().info(f'symmetric obstacle -> escape (L={left:.2f} C={center:.2f} R={right:.2f})')
            self.start_escape()
            return

        #prio 4: asymmetric escape
        if self.asymmetric_obstacle_detected():
            self.get_logger().info('asymmetric escape', throttle_duration_sec=1.0)
            self.avoid_obstacle()
            return

        #prio 5: random turn
        if self.random_turning:
            self.perform_random_turn()
            return
        if self.distance_since_turn >= self.FOOT:
            self.start_random_turn()
            return

        #Prio 6: else
        self.drive_forward()
    
    def halt(self):
        """Stop the robot"""
        self.publish_cmd(0.0, 0.0)
        self.last_speed = 0.0
    
    def teleop_callback(self, msg):
        self.teleop_twist = msg.twist
        self.last_teleop_time = self.get_clock().now()
  
    def keyboard_command_available(self):
        if self.last_teleop_time is None:
            return False
        age = (self.get_clock().now() - self.last_teleop_time).nanoseconds / 1e9
        return age < self.TELEOP_TIMEOUT

    def keyboard_control(self):
        self.publish_cmd(self.teleop_twist.linear.x, self.teleop_twist.angular.z)
        self.last_speed = 0.0

    def symmetric_obstacle_detected(self):
        """
        Detect symmetric obstacle ahead
        (Equal distances on left and right sides of the robot)
        """
        left = self.get_average_range(
            math.radians(20),
            math.radians(60)
        )
        center = self.get_average_range(
            math.radians(-15),
            math.radians(15)
        )
        right = self.get_average_range(
            math.radians(-60),
            math.radians(-20)
        )

        if center > self.OBSTACLE_DISTANCE:
            return False

        if left == float('inf') or right == float('inf'):
            return False

        difference = abs(left-right)
        return difference < 0.20

    def start_escape(self):
        """
        Start escape move
        Approx 180 dif self.distanceg turn
        """
        self.escaping = True
        self.escape_remaining = self.random.uniform(
            self.ESCAPE_TURN_MIN,
            self.ESCAPE_TURN_MAX
        )

        self.escape_direction = self.random.choice(
            [-1.0,1.0]
        )

        self.get_logger().info(
            'starting symmetric escape'
        )

    def escape_obstacle(self):
        angular_speed = self.ESCAPE_TURN_SPEED
        self.publish_cmd(0.0, self.escape_direction * angular_speed)
  
        dt = 0.05
  
        self.escape_remaining -= angular_speed * dt

        if self.escape_remaining <= 0.0:
            self.escaping = False    
            self.distance_since_turn = 0.0
            self.halt()
            self.get_logger().info(
                'escape complete'
            )
    
    def asymmetric_obstacle_detected(self):
        left = self.get_average_range(
            math.radians(20),
            math.radians(60)
        )
        center = self.get_average_range(
            math.radians(-15),
            math.radians(15)
        )
        right = self.get_average_range(
            math.radians(-60),
            math.radians(-20)
        )

        if min(left, center, right) > self.OBSTACLE_DISTANCE:
            return False

        if abs(left-right) < 0.20:
            return False

        return True

    def avoid_obstacle(self):
        turn = self.AVOID_TURN_SPEED

        left = self.get_average_range(
            math.radians(20),
            math.radians(60)
        )
        right = self.get_average_range(
            math.radians(-60),
            math.radians(-20)
        )
  
        self.publish_cmd(0.0, -turn if left < right else turn)
        self.last_speed = 0.0
  
    def start_random_turn(self):
        angle = self.random.uniform(-self.RANDOM_TURN_ANGLE, self.RANDOM_TURN_ANGLE)

        self.random_turn_remaining = abs(angle)

        if angle >= 0:
            self.random_turn_direction = 1.0
        else:
            self.random_turn_direction = -1.0
   
        self.random_turning = True

        self.distance_since_turn = 0.0
  
    def perform_random_turn(self):
        angular_speed = self.RANDOM_TURN_SPEED
        dt = 0.05
        self.last_speed = 0.0

        self.publish_cmd(0.0, self.random_turn_direction * angular_speed)
    
        self.random_turn_remaining -= angular_speed * dt

        if self.random_turn_remaining <= 0.0:
            self.random_turning = False
   
            self.halt()
  
    def drive_forward(self):
        self.publish_cmd(self.DRIVE_SPEED, 0.0)
        self.last_speed = self.DRIVE_SPEED
  
    #LiDAR
 
    def get_average_range(self, start_angle, end_angle):
        if self.scan is None:
            return float('inf')

        offset = self.LIDAR_YAW_OFFSET

        values = []
        angle = self.scan.angle_min

        for r in self.scan.ranges:
            robot_angle = math.atan2(math.sin(angle + offset), math.cos(angle + offset))
            if start_angle <= robot_angle <= end_angle:
                if (
                    math.isfinite(r)
                    and r >= self.scan.range_min
                    and r <= self.scan.range_max
                ):
                    values.append(r)
            angle += self.scan.angle_increment
        if not values:
            return float('inf')
        return sum(values) / len(values)

    #Time
    def update_time(self):
        now = self.get_clock().now()

        dt = (now - self.last_time).nanoseconds / 1e9

        self.last_time = now        
  
        return dt

    def publish_map(self):
        """Publish the occupancy grid on /map."""
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = 'odom'
        grid.info.resolution = self.mapper.resolution
        grid.info.width = self.mapper.width
        grid.info.height = self.mapper.height
        grid.info.origin.position.x = self.mapper.origin_x
        grid.info.origin.position.y = self.mapper.origin_y
        grid.info.origin.orientation.w = 1.0
        grid.data = array.array('b', self.mapper.to_occupancy_data().tobytes())
        self.map_pub.publish(grid)

    def done_turning(self):
        """Return True once the robot has not turned for MAP_SETTLE_TIME."""
        if self.last_turn_time is None:
            return True
        age = (self.get_clock().now() - self.last_turn_time).nanoseconds / 1e9
        return age > self.MAP_SETTLE_TIME

    def read_sectors(self):
        """Return average (left, center, right) ranges in meters."""
        left = self.get_average_range(math.radians(20), math.radians(60))
        center = self.get_average_range(math.radians(-15), math.radians(15))
        right = self.get_average_range(math.radians(-60), math.radians(-20))
        return left, center, right


def main(args=None):
    rclpy.init(args=args)

    controller = RobotController()
 
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass

    finally:
        controller.halt()
        controller.destroy_node()
        rclpy.shutdown()
    
  
if __name__ == '__main__':
    main()
