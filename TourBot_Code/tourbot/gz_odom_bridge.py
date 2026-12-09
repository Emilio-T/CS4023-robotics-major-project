
import rclpy
from rclpy.node import Node

from tf2_ros import TransformBroadcaster
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped


class GzOdomBridge(Node):
    def __init__(self):
        super().__init__('gz_odom_bridge')

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.subscription = self.create_subscription(
            TFMessage,
            '/world_dynamic_pose',
            self.pose_callback,
            10
        )

        self.initial_x = None
        self.initial_y = None
        self.initial_yaw = None

        self.get_logger().info('Gazebo odometry bridge started')

    def pose_callback(self, msg):
        if not msg.transforms:
            return

        # First transform is the turtlebot4 model pose.
        pose = msg.transforms[0].transform
        p = pose.translation
        q = pose.rotation

        # Extract yaw from quaternion.
        yaw = __import__('math').atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        if self.initial_x is None:
            self.initial_x = p.x
            self.initial_y = p.y
            self.initial_yaw = yaw

        # Express pose relative to the initial robot position.
        import math
        dx = p.x - self.initial_x
        dy = p.y - self.initial_y
        c = math.cos(self.initial_yaw)
        s = math.sin(self.initial_yaw)

        x = c * dx + s * dy
        y = -s * dx + c * dy
        relative_yaw = yaw - self.initial_yaw

        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = math.sin(relative_yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(relative_yaw / 2.0)

        self.odom_pub.publish(odom)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'

        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = 0.0
        transform.transform.rotation = odom.pose.pose.orientation

        self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = GzOdomBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
