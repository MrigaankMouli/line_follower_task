#!/usr/bin/env python3
"""Connect the camera and velocity topics to the line-following controller."""

from math import atan2, cos, sin

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from line_follower_robot.cmd_vel import CmdVelConverter
from line_follower_robot.image_processing import detect_line
from line_follower_robot.pid_control import PIDController


class LineFollowerNode(Node):

    def __init__(self):
        super().__init__('line_follower_node')

        # --- tunable parameters ---
        self.declare_parameter('linear_speed', 0.12)
        self.declare_parameter('kp', 2.5)
        self.declare_parameter('kd', 0.3)
        self.declare_parameter('black_threshold', 90)  # 0-255 grayscale
        self.declare_parameter('lateral_gain', 1.5)
        self.declare_parameter('lost_line_turn_speed', 0.6)
        self.declare_parameter('max_turn_speed', 1.8)

        self.black_threshold = self.get_parameter('black_threshold').value
        self.lateral_gain = self.get_parameter('lateral_gain').value
        self.bridge = CvBridge()
        self.odometry: Odometry | None = None
        self.controller = PIDController(
            kp=self.get_parameter('kp').value,
            kd=self.get_parameter('kd').value,
        )
        self.cmd_vel = CmdVelConverter(
            linear_speed=self.get_parameter('linear_speed').value,
            lost_line_turn_speed=self.get_parameter('lost_line_turn_speed').value,
            max_turn_speed=self.get_parameter('max_turn_speed').value,
        )

        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.direction_pub = self.create_publisher(Vector3Stamped, '~/line_direction', 10)
        self.line_pose_pub = self.create_publisher(PoseStamped, '~/line_pose', 10)

        self.get_logger().info('Waiting for camera images and odometry...')

    def odom_callback(self, msg: Odometry) -> None:
        self.odometry = msg

    def image_callback(self, msg: Image) -> None:
        odometry = self.odometry
        if odometry is None:
            return

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        line = detect_line(frame, self.black_threshold)
        if line is None:
            self.controller.reset()
            self.cmd_pub.publish(self.cmd_vel.to_twist(None, 0.0))
            return

        q = odometry.pose.pose.orientation
        yaw = atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))
        # The downward camera's image up and left align with the robot's +X and +Y.
        line_yaw = yaw + line.heading
        direction = Vector3Stamped()
        direction.header = odometry.header
        direction.vector.x = cos(line_yaw)
        direction.vector.y = sin(line_yaw)
        self.direction_pub.publish(direction)

        line_pose = PoseStamped()
        line_pose.header = odometry.header
        line_pose.pose.position = odometry.pose.pose.position
        line_pose.pose.orientation.z = sin(line_yaw / 2.0)
        line_pose.pose.orientation.w = cos(line_yaw / 2.0)
        self.line_pose_pub.publish(line_pose)

        target_yaw = line_yaw + atan2(self.lateral_gain * line.lateral_offset, 1.0)
        yaw_error = target_yaw - yaw
        error = atan2(sin(yaw_error), cos(yaw_error))
        angular_z = self.controller.update(error)
        self.cmd_pub.publish(self.cmd_vel.to_twist(error, angular_z))


def main(args=None):
    rclpy.init(args=args)
    node = LineFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop = Twist()
        node.cmd_pub.publish(stop)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
