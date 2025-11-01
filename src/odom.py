#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from uuv_sensor_ros_plugins_msgs.msg import DVL
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, Point, Vector3, Vector3Stamped
from std_msgs.msg import Header
from scipy.spatial.transform import Rotation
import numpy as np

class DVLIMUOdometry(Node):
    def __init__(self):
        super().__init__('dvl_imu_odometry_node')

        # SUBSCRIBE TO THE CORRECT DVL TOPIC!
        self.subscription_dvl = self.create_subscription(
            DVL,
            '/rexrov/dvl/filtered', 
            self.dvl_callback,
            10)

        self.subscription_imu = self.create_subscription(
            Imu,
            '/rexrov/imu/filtered',
            self.imu_callback,
            10)

        self.odom_publisher = self.create_publisher(Odometry, '/rexrov/odom', 10)
        self.velocity_publisher = self.create_publisher(Vector3Stamped, '/rexrov/velocity', 10)

        self.last_time = None
        self.position = np.array([0.0, 0.0, 0.0])
        self.velocity = np.array([0.0, 0.0, 0.0])
        self.orientation_q = [0.0, 0.0, 0.0, 1.0]
        self.angular_velocity = np.array([0.0, 0.0, 0.0])

    def imu_callback(self, msg: Imu):
        q = np.array([
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w
        ])
        norm = np.linalg.norm(q)
        if norm > 0:
            self.orientation_q = (q / norm).tolist()
        else:
            self.orientation_q = [0.0, 0.0, 0.0, 1.0]

        self.angular_velocity = np.array([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z
        ])

    def dvl_callback(self, msg: DVL):
        now = self.get_clock().now()
        if self.last_time is None:
            self.last_time = now
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if dt <= 0 or dt > 1.0:
            self.get_logger().warn(f"Skipping odometry integration due to unreasonable dt: {dt}")
            return

        # Use DVL velocity directly
        linear_vel_body = np.array([msg.velocity.x, msg.velocity.y, msg.velocity.z])
        self.velocity = linear_vel_body

        # Normalize quaternion
        q = np.array(self.orientation_q)
        norm = np.linalg.norm(q)
        if norm > 0:
            q = q / norm
        else:
            q = np.array([0.0, 0.0, 0.0, 1.0])

        r = Rotation.from_quat([q[0], q[1], q[2], q[3]])
        R = r.as_matrix()
        linear_vel_world = R @ linear_vel_body

        # Integrate position safely
        if np.all(np.isfinite(linear_vel_world)):
            self.position += linear_vel_world * dt

        # Build and publish Odometry message
        odom_msg = Odometry()
        odom_msg.header = Header()
        odom_msg.header.stamp = now.to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        odom_msg.pose.pose.position = Point(
            x=float(self.position[0]),
            y=float(self.position[1]),
            z=float(self.position[2])
        )
        odom_msg.pose.pose.orientation = Quaternion(
            x=float(q[0]),
            y=float(q[1]),
            z=float(q[2]),
            w=float(q[3])
        )

        # Use DVL velocity as odom twist.linear
        odom_msg.twist.twist.linear = Vector3(
            z=float(msg.velocity.x),
            y=float(msg.velocity.y),
            x=float(msg.velocity.z)
        )
        odom_msg.twist.twist.angular = Vector3(
            x=float(self.angular_velocity[0]),
            y=float(self.angular_velocity[1]),
            z=float(self.angular_velocity[2])
        )

        self.odom_publisher.publish(odom_msg)

        # Publish velocity as Vector3Stamped
        vel_msg = Vector3Stamped()
        vel_msg.header.stamp = now.to_msg()
        vel_msg.header.frame_id = 'base_link'
        vel_msg.vector = Vector3(
            x=float(msg.velocity.x),
            y=float(msg.velocity.y),
            z=float(msg.velocity.z)
        )
        self.velocity_publisher.publish(vel_msg)

def main(args=None):
    rclpy.init(args=args)
    node = DVLIMUOdometry()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

