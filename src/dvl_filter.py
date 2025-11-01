# # #!/usr/bin/env python3

# # import rclpy
# # from rclpy.node import Node
# # from uuv_sensor_ros_plugins_msgs.msg import DVL, DVLBeam
# # import numpy as np
# # from scipy.spatial.transform import Rotation
# # from collections import deque

# # class DVLEKF:
# #     def __init__(self):
# #         # State: [vx, vy, vz] (velocity only)
# #         self.x = np.zeros(3)
# #         self.P = np.eye(3) * 0.1
# #         self.Q = np.diag([1e-4, 1e-4, 1e-4])  # Low process noise for smoothness
# #         self.R = np.diag([0.3, 0.3, 0.3])     # Higher measurement noise

# #     def predict(self, dt):
# #         F = np.eye(3)  # Constant velocity model
# #         G = dt * np.eye(3)
# #         self.x = F @ self.x
# #         self.P = F @ self.P @ F.T + G @ self.Q @ G.T

# #     def update(self, velocity_measurement):
# #         H = np.eye(3)  # Direct velocity measurement
# #         y = velocity_measurement - H @ self.x
# #         S = H @ self.P @ H.T + self.R
# #         K = self.P @ H.T @ np.linalg.inv(S)
# #         self.x += K @ y
# #         self.P = (np.eye(3) - K @ H) @ self.P

# # def estimate_velocity_from_beams(beams):

# #     H = []
# #     z = []
# #     for beam in beams:
# #         if beam.range > 1e3 or abs(beam.velocity) > 10:
# #             continue
# #         q = beam.pose.pose.orientation
# #         r = Rotation.from_quat([q.x, q.y, q.z, q.w])
# #         dir_vec = r.apply([0, 0, 1])  # DVL beams point along +Z in their local frame
# #         H.append(dir_vec)
# #         z.append(beam.velocity)
# #     H = np.array(H)
# #     z = np.array(z)
# #     if H.shape[0] >= 3:
# #         v, _, _, _ = np.linalg.lstsq(H, z, rcond=None)
# #     else:
# #         v = np.zeros(3)
# #     return v

# # class DVLFilterNode(Node):
# #     def __init__(self):
# #         super().__init__('dvl_ekf_filter')
# #         self.subscription = self.create_subscription(
# #             DVL,
# #             '/rexrov/dvl',
# #             self.dvl_callback,
# #             10
# #         )
# #         self.publisher = self.create_publisher(
# #             DVL,
# #             '/rexrov/dvl/filtered',
# #             10
# #         )
# #         self.ekf = DVLEKF()
# #         self.last_time = None
# #         self.vel_hist = deque(maxlen=5)  # For moving average smoothing
# #         self.get_logger().info('DVL EKF Filter Node initialized')

# #     def dvl_callback(self, msg):
# #         current_time = self.get_clock().now()
# #         if self.last_time is None:
# #             self.last_time = current_time
# #             return
# #         dt = (current_time - self.last_time).nanoseconds * 1e-9
# #         self.last_time = current_time

# #         # Filter beams for validity
# #         valid_beams = [b for b in msg.beams if b.range < 1e3 and abs(b.velocity) < 10]
# #         if len(valid_beams) >= 3:
# #             velocity_measurement = estimate_velocity_from_beams(valid_beams)
# #         else:
# #             velocity_measurement = np.zeros(3)

# #         self.ekf.predict(dt)
# #         self.ekf.update(velocity_measurement)

# #         # Moving average smoothing
# #         self.vel_hist.append(self.ekf.x.copy())
# #         smoothed_vel = np.mean(self.vel_hist, axis=0)

# #         # Create filtered DVL message
# #         filtered_msg = DVL()
# #         filtered_msg.header.stamp = current_time.to_msg()
# #         filtered_msg.header.frame_id = msg.header.frame_id
# #         filtered_msg.beams = []
# #         for beam in msg.beams:
# #             new_beam = DVLBeam()
# #             new_beam.velocity = beam.velocity
# #             new_beam.range = beam.range
# #             new_beam.velocity_covariance = beam.velocity_covariance
# #             new_beam.range_covariance = beam.range_covariance
# #             new_beam.pose = beam.pose
# #             filtered_msg.beams.append(new_beam)

# #         filtered_msg.velocity.x = float(smoothed_vel[0])
# #         filtered_msg.velocity.y = float(smoothed_vel[1])
# #         filtered_msg.velocity.z = float(smoothed_vel[2])

# #         filtered_msg.velocity_covariance = [
# #             float(self.ekf.P[0,0]), 0.0, 0.0,
# #             0.0, float(self.ekf.P[1,1]), 0.0,
# #             0.0, 0.0, float(self.ekf.P[2,2])
# #         ]

# #         filtered_msg.altitude = msg.altitude

# #         self.publisher.publish(filtered_msg)

# # def main(args=None):
# #     rclpy.init(args=args)
# #     node = DVLFilterNode()
# #     try:
# #         rclpy.spin(node)
# #     except KeyboardInterrupt:
# #         node.get_logger().info('Node stopped cleanly')
# #     finally:
# #         node.destroy_node()
# #         rclpy.shutdown()

# # if __name__ == '__main__':
# #     main()

# #!/usr/bin/env python3

# import rclpy
# from rclpy.node import Node
# from uuv_sensor_ros_plugins_msgs.msg import DVL, DVLBeam
# import numpy as np
# from scipy.spatial.transform import Rotation
# from collections import deque


# class DVLEKF:
#     def __init__(self):
#         # State: [vx, vy, vz] (velocity only)
#         self.x = np.zeros(3)
#         self.P = np.eye(3) * 0.1
#         self.Q = np.diag([1e-3, 1e-3, 1e-3])  # Increased process noise
#         self.R = np.diag([0.1, 0.1, 0.1])     # Decreased measurement noise

#     def predict(self, dt):
#         F = np.eye(3)  # Constant velocity model
#         G = dt * np.eye(3)
#         self.x = F @ self.x
#         self.P = F @ self.P @ F.T + G @ self.Q @ G.T

#     def update(self, velocity_measurement):
#         H = np.eye(3)  # Direct velocity measurement
#         y = velocity_measurement - H @ self.x
#         S = H @ self.P @ H.T + self.R
#         K = self.P @ H.T @ np.linalg.inv(S)
#         self.x += K @ y
#         self.P = (np.eye(3) - K @ H) @ self.P


# def estimate_velocity_from_beams(beams):
#     H = []
#     z = []
#     for beam in beams:
#         if beam.range > 1e3 or abs(beam.velocity) > 10:
#             continue
#         q = beam.pose.pose.orientation
#         # Confirm quaternion order is (x,y,z,w) for scipy Rotation
#         r = Rotation.from_quat([q.x, q.y, q.z, q.w])
#         dir_vec = r.apply([0, 0, 1])  # DVL beams point along +Z in their local frame
#         H.append(dir_vec)
#         z.append(beam.velocity)
#     H = np.array(H)
#     z = np.array(z)
#     if H.shape[0] >= 3:
#         v, _, _, _ = np.linalg.lstsq(H, z, rcond=None)
#     else:
#         v = np.zeros(3)
#     return v


# class DVLFilterNode(Node):
#     def __init__(self):
#         super().__init__('dvl_ekf_filter')
#         self.subscription = self.create_subscription(
#             DVL,
#             '/rexrov/dvl',
#             self.dvl_callback,
#             10
#         )
#         self.publisher = self.create_publisher(
#             DVL,
#             '/rexrov/dvl/filtered',
#             10
#         )
#         self.ekf = DVLEKF()
#         self.last_time = None
#         self.vel_hist = deque(maxlen=5)  # For moving average smoothing
#         self.get_logger().info('DVL EKF Filter Node initialized')

#     def dvl_callback(self, msg):
#         current_time = self.get_clock().now()
#         if self.last_time is None:
#             self.last_time = current_time
#             return

#         dt = (current_time - self.last_time).nanoseconds * 1e-9
#         if dt <= 0:
#             # Avoid processing if time difference is zero or negative
#             return
#         self.last_time = current_time

#         valid_beams = [b for b in msg.beams if b.range < 1e3 and abs(b.velocity) < 10]
#         self.get_logger().debug(f'Valid beams count: {len(valid_beams)}')

#         if len(valid_beams) >= 3:
#             velocity_measurement = estimate_velocity_from_beams(valid_beams)
#         else:
#             velocity_measurement = np.zeros(3)

#         self.get_logger().debug(f'Velocity measurement from beams: {velocity_measurement}')
#         self.ekf.predict(dt)
#         self.ekf.update(velocity_measurement)
#         self.get_logger().debug(f'EKF state estimate: {self.ekf.x}')

#         self.vel_hist.append(self.ekf.x.copy())
#         smoothed_vel = np.mean(self.vel_hist, axis=0)

#         filtered_msg = DVL()
#         filtered_msg.header.stamp = current_time.to_msg()
#         filtered_msg.header.frame_id = msg.header.frame_id
#         filtered_msg.beams = []
#         for beam in msg.beams:
#             new_beam = DVLBeam()
#             new_beam.velocity = beam.velocity
#             new_beam.range = beam.range
#             new_beam.velocity_covariance = beam.velocity_covariance
#             new_beam.range_covariance = beam.range_covariance
#             new_beam.pose = beam.pose
#             filtered_msg.beams.append(new_beam)

#         filtered_msg.velocity.x = float(smoothed_vel[0])
#         filtered_msg.velocity.y = float(smoothed_vel[1])
#         filtered_msg.velocity.z = float(smoothed_vel[2])

#         filtered_msg.velocity_covariance = [
#             float(self.ekf.P[0,0]), 0.0, 0.0,
#             0.0, float(self.ekf.P[1,1]), 0.0,
#             0.0, 0.0, float(self.ekf.P[2,2])
#         ]

#         filtered_msg.altitude = msg.altitude

#         self.publisher.publish(filtered_msg)


# def main(args=None):
#     rclpy.init(args=args)
#     node = DVLFilterNode()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         node.get_logger().info('Node stopped cleanly')
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()


# if __name__ == '__main__':
#     main()


#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from uuv_sensor_ros_plugins_msgs.msg import DVL, DVLBeam
import numpy as np
from collections import deque

class DVLEKF:
    def __init__(self):
        # State: [vx, vy, vz] (velocity)
        self.x = np.zeros(3)
        self.P = np.eye(3) * 0.1
        self.Q = np.diag([1e-3, 1e-3, 1e-3])
        self.R = np.diag([0.1, 0.1, 0.1])

    def predict(self, dt):
        F = np.eye(3)  # Constant velocity
        G = dt * np.eye(3)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ self.Q @ G.T

    def update(self, velocity_meas):
        H = np.eye(3)
        y = velocity_meas - H @ self.x
        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ y
        self.P = (np.eye(3) - K @ H) @ self.P

class DVLFilterNode(Node):
    def __init__(self):
        super().__init__('dvl_ekf_filter')
        self.subscription = self.create_subscription(
            DVL, '/rexrov/dvl', self.dvl_callback, 10
        )
        self.publisher = self.create_publisher(
            DVL, '/rexrov/dvl/filtered', 10
        )
        self.ekf = DVLEKF()
        self.last_time = None
        self.vel_hist = deque(maxlen=5)

    def dvl_callback(self, msg):
        current_time = self.get_clock().now()
        if self.last_time is None:
            self.last_time = current_time
            return

        dt = (current_time - self.last_time).nanoseconds * 1e-9
        if dt <= 0:
            return
        self.last_time = current_time

        # Use the DVL's provided velocity directly:
        velocity_meas = np.array([msg.velocity.x, msg.velocity.y, msg.velocity.z])

        # Debug: log measurement
        self.get_logger().debug(f"DVL measured velocity: {velocity_meas}")

        self.ekf.predict(dt)
        self.ekf.update(velocity_meas)

        self.vel_hist.append(self.ekf.x.copy())
        smoothed_vel = np.mean(self.vel_hist, axis=0)

        filtered_msg = DVL()
        filtered_msg.header.stamp = current_time.to_msg()
        filtered_msg.header.frame_id = msg.header.frame_id
        filtered_msg.beams = []
        for beam in msg.beams:
            new_beam = DVLBeam()
            new_beam.velocity = beam.velocity
            new_beam.range = beam.range
            new_beam.velocity_covariance = beam.velocity_covariance
            new_beam.range_covariance = beam.range_covariance
            new_beam.pose = beam.pose
            filtered_msg.beams.append(new_beam)

        filtered_msg.velocity.x = float(smoothed_vel[0])
        filtered_msg.velocity.y = float(smoothed_vel[1])
        filtered_msg.velocity.z = float(smoothed_vel[2])

        filtered_msg.velocity_covariance = [
            float(self.ekf.P[0,0]), 0.0, 0.0,
            0.0, float(self.ekf.P[1,1]), 0.0,
            0.0, 0.0, float(self.ekf.P[2,2])
        ]

        filtered_msg.altitude = msg.altitude

        self.publisher.publish(filtered_msg)

def main(args=None):
    rclpy.init(args=args)
    node = DVLFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Node stopped cleanly')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
