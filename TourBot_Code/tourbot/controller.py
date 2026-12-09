# Adapted from our project 2 controller code, with updates for task priority.
# This is the reactive layer. Nav2 publishes its commands to /cmd_vel_nav2 and
# this node is the only thing that publishes /cmd_vel. Each tick it
# runs the behaviors in behaviors.py in priority order. The old wandering
# behaviors and the mapper are gone. The tour uses the saved map and Nav2's plan.

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
from nav_msgs.msg import Odometry
from action_msgs.msg import GoalStatus, GoalStatusArray

from p2_robot.behaviors import TICK_DT, Command, RobotState, default_behaviors

class RobotController(Node):

    MAP_SETTLE_TIME = 0.5

    def __init__(self):
        super().__init__('robot_controller')
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.hazard_sub = self.create_subscription(HazardDetectionVector, '/hazard_detection', self.hazard_callback, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.teleop_sub = self.create_subscription(TwistStamped, '/teleop_cmd_vel', self.teleop_callback, 10)
        self.nav2_sub = self.create_subscription(TwistStamped, '/cmd_vel_nav2', self.nav2_callback, 10)
        # Nav2's goal status tells us when it is working on a goal
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.nav2_status_sub = self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.nav2_status_callback, status_qos)
        
        #sensor states
        self.state = RobotState()
        self.behaviors = default_behaviors()
        self.active_behavior = None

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
    
    def halt(self):
        """Stop the robot"""
        self.publish_cmd(0.0, 0.0)
  
    def scan_callback(self, msg):
        """Store the latest scan."""
        self.state.scan = msg

    def hazard_callback(self, msg):
        """Record the time of the latest bump."""
        for detection in msg.detections:
            if detection.type == HazardDetection.BUMP:
                self.state.last_contact_time = self.now_sec()
                return

    def teleop_callback(self, msg):
        self.state.teleop = (msg.twist.linear.x, msg.twist.angular.z)
        self.state.last_teleop_time = self.now_sec()

    def nav2_callback(self, msg):
        """Store Nav2's latest command. FollowNav2 passes it on to the motors."""
        self.state.nav2_cmd = (msg.twist.linear.x, msg.twist.angular.z)
        self.state.last_nav2_time = self.now_sec()

    def nav2_status_callback(self, msg):
        """Nav2 is navigating if any of its navigate_to_pose goals is executing."""
        navigating = False
        for goal in msg.status_list:
            if goal.status == GoalStatus.STATUS_EXECUTING:
                navigating = True
        self.state.nav2_navigating = navigating

    def odom_callback(self, msg):
        """Track position, used to tell if the robot is stuck."""
        self.state.now = self.now_sec()
        self.state.update_position(msg.pose.pose.position.x, msg.pose.pose.position.y)

    #Control loop
    def control_loop(self):
        """
        Priority-based reactive controller.
        
        Priority:
  
        1.Collision
        2.Keyboard Input
        3.Symmetric obstacle escape
        4.Asymmetric obstacle Avoidance
        5.Follow Nav2
          """
        self.state.now = self.now_sec()
        self.state.update_sectors()
        self.state.update_stuck()

        chosen, cmd = None, Command()

        for behavior in self.behaviors:
            result = behavior.step(self.state)
            if result is not None:
                chosen, cmd = behavior, result
                break

        self.publish_cmd(cmd.linear, cmd.angular)
        self.log_decision(chosen, cmd)

    def log_decision(self, chosen, cmd):
        # Log if the active behavior changes or the behavior has a message
        name = chosen.name if chosen is not None else 'none'
        if name != self.active_behavior or cmd.message:
            text = f'[{name}] {cmd.message}'.rstrip()
            self.get_logger().info(text)
        self.active_behavior = name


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