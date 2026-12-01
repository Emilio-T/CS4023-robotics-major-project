# Adapted from our project 2 controller code, with updates for task priority
# and removing the random wandering feature.

import math 
import array

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, DurabilityPolicy, QoSProfile

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
from nav_msgs.msg import Odometry, OccupancyGrid

from p2_robot.mapper import OccupancyGridMapper
from p2_robot.behaviors import (
    LIDAR_YAW_OFFSET, LIDAR_X_OFFSET, TICK_DT,
    Command, RobotState, default_behaviors,
)

class RobotController(Node):

    MAP_SETTLE_TIME = 0.5

    def __init__(self):
        super().__init__('robot_controller')
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.hazard_sub = self.create_subscription(HazardDetectionVector, '/hazard_detection', self.hazard_callback, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.teleop_sub = self.create_subscription(TwistStamped, '/teleop_cmd_vel', self.teleop_callback, 10)
        
        #sensor states
        self.state = RobotState()
        self.behaviors = default_behaviors()
        self.active_behavior = None
        
        # Odom states
        self.yaw = 0.0
        self.last_x = None    
        self.last_y = None

        #Timing
        self.last_time = self.get_clock().now()

        # Keyboard states
        self.teleop_twist = None
        self.last_teleop_time = None
        self.TELEOP_TIMEOUT = 0.5

        # Mapping
        self.last_turn_time = None
        self.mapper = OccupancyGridMapper()
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.map_timer = self.create_timer(1.0, self.publish_map)

        self.timer = self.create_timer(TICK_DT, self.control_loop)
        self.get_logger().info('Robot Controller Started')
    
    def now_sec(self):
        # Get the current time in seconds

        return self.get_clock().now().nanoseconds / 1e9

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
    
    def halt(self):
        """Stop the robot"""
        self.publish_cmd(0.0, 0.0)
  
    def scan_callback(self, msg):
        """Store the latest scan and add it to the map."""
        self.state.scan = msg
        if self.last_x is not None and self.done_turning():
            self.mapper.update(self.last_x, self.last_y, self.yaw, msg,
                               LIDAR_YAW_OFFSET, LIDAR_X_OFFSET)

    def hazard_callback(self, msg):
        """Record the time of the latest bump."""
        for detection in msg.detections:
            if detection.type == HazardDetection.BUMP:
                self.state.last_contact_time = self.now_sec()
                return

    def teleop_callback(self, msg):
        self.state.teleop = (msg.twist.linear.x, msg.twist.angular.z)
        self.state.last_teleop_time = self.now_sec()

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
            if self.state.driving:
                self.state.distance_since_turn += distance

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
        self.state.now = self.now_sec()
        self.state.update_sectors()

        chosen, cmd = None, Command()

        for behavior in self.behaviors:
            result = behavior.step(self.state)
            if result is not None:
                chosen, cmd = behavior, result
                break

        self.state.driving = cmd.driving
        self.publish_cmd(cmd.linear, cmd.angular)

    def log_decision(self, chosen, cmd):
        # Log if the active behavior changes or the behavior has a message
        name = chosen.name if chosen is not None else 'none'
        if name != self.active_behavior or cmd_message:
            text = f'[{name}] {cmd.message}'.rstrip()
            self.get_logger().info(text)
        self.active_behavior = name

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