#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import numpy as np

class IMUEKF:
    def __init__(self):
        # State: [q0, q1, q2, q3, bgx, bgy, bgz]
        self.x = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.P = np.eye(7) * 0.1
        self.Q = np.diag([1e-6, 1e-6, 1e-6, 1e-6, 1e-8, 1e-8, 1e-8])
        self.R_accel = np.eye(3) * 1.6e-5
        self.gravity = np.array([0.0, 0.0, -9.81])

    def predict(self, angular_vel, dt):
        q = self.x[:4]
        bg = self.x[4:]

        # Corrected angular velocity
        omega = angular_vel - bg

        # Omega matrix for quaternion derivative
        Omega = np.array([
            [0,      -omega[0], -omega[1], -omega[2]],
            [omega[0], 0,        omega[2], -omega[1]],
            [omega[1], -omega[2], 0,        omega[0]],
            [omega[2], omega[1], -omega[0], 0]
        ])

        # Quaternion update (first-order, small angle approx)
        F_q = np.eye(4) + 0.5 * Omega * dt

        # Full state transition
        F = np.eye(7)
        F[:4, :4] = F_q

        # Process noise Jacobian
        G = np.zeros((7, 7))
        # Quaternion part (approximate, for simplicity)
        G[:4, :4] = 0.5 * dt * np.eye(4)
        # Bias part
        G[4:, 4:] = dt * np.eye(3)

        # State update
        self.x[:4] = F_q @ q
        self.x[:4] /= np.linalg.norm(self.x[:4])  # Normalize quaternion

        # Covariance update
        self.P = F @ self.P @ F.T + G @ self.Q @ G.T

    def update(self, linear_acc):
        q = self.x[:4]
        R = self.quat_to_rotm(q)
        h = R.T @ self.gravity  # Predicted gravity in body frame

        # Jacobian H: Only quaternion part affects gravity
        H = np.zeros((3, 7))
        eps = 1e-6
        for i in range(4):
            dq = np.zeros(4)
            dq[i] = eps
            q_perturbed = q + dq
            q_perturbed /= np.linalg.norm(q_perturbed)
            R_perturbed = self.quat_to_rotm(q_perturbed)
            h_perturbed = R_perturbed.T @ self.gravity
            H[:, i] = (h_perturbed - h) / eps

        # Innovation
        y = linear_acc - h
        S = H @ self.P @ H.T + self.R_accel
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ y
        self.x[:4] /= np.linalg.norm(self.x[:4])  # Normalize quaternion
        I = np.eye(7)
        self.P = (I - K @ H) @ self.P

    def quat_to_rotm(self, q):
        # Standard quaternion to rotation matrix
        q0, q1, q2, q3 = q
        return np.array([
            [1 - 2*(q2**2 + q3**2),     2*(q1*q2 - q0*q3),     2*(q1*q3 + q0*q2)],
            [    2*(q1*q2 + q0*q3), 1 - 2*(q1**2 + q3**2),     2*(q2*q3 - q0*q1)],
            [    2*(q1*q3 - q0*q2),     2*(q2*q3 + q0*q1), 1 - 2*(q1**2 + q2**2)]
        ])

class IMUFilterNode(Node):
    def __init__(self):
        super().__init__('imu_ekf_filter')
        self.subscription = self.create_subscription(
            Imu,
            '/rexrov/imu',
            self.imu_callback,
            10
        )
        self.publisher = self.create_publisher(
            Imu,
            '/rexrov/imu/filtered',
            10
        )
        self.ekf = IMUEKF()
        self.last_time = None

    def imu_callback(self, msg):
        current_time = self.get_clock().now()
        if self.last_time is None:
            self.last_time = current_time
            return
        dt = (current_time - self.last_time).nanoseconds * 1e-9
        self.last_time = current_time

        angular_vel = np.array([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z
        ])
        linear_acc = np.array([
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z
        ])

        self.ekf.predict(angular_vel, dt)
        self.ekf.update(linear_acc)

        filtered_msg = Imu()
        filtered_msg.header = msg.header
        filtered_msg.orientation.x = self.ekf.x[1]
        filtered_msg.orientation.y = self.ekf.x[2]
        filtered_msg.orientation.z = self.ekf.x[3]
        filtered_msg.orientation.w = self.ekf.x[0]
        filtered_msg.angular_velocity = msg.angular_velocity
        filtered_msg.linear_acceleration = msg.linear_acceleration

        self.publisher.publish(filtered_msg)

def main(args=None):
    rclpy.init(args=args)
    node = IMUFilterNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

