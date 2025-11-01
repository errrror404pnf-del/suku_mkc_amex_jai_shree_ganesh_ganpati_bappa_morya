#!/usr/bin/env python3
# Copyright (c) 2020 The Plankton Authors.
# Licensed under the Apache License, Version 2.0

import numpy
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
import geometry_msgs.msg as geometry_msgs
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult

# Local modules
from uuv_PID import PIDRegulator
import tf_quaternion.transformations as transf
from plankton_utils.time import time_in_float_sec_from_msg
from plankton_utils.time import is_sim_time


class VelocityControllerNode(Node):
    def __init__(self, name, **kwargs):
        print('VelocityControllerNode: initializing node')
        super().__init__(name, **kwargs)

        self.config = {}
        self.v_linear_des = numpy.zeros(3)
        self.v_angular_des = numpy.zeros(3)

        # Declare parameters for each axis separately
        # Linear
        self._declare_and_fill_map("linear_x_p", 1.0, "P gain linear X", self.config)
        self._declare_and_fill_map("linear_x_i", 0.0, "I gain linear X", self.config)
        self._declare_and_fill_map("linear_x_d", 0.0, "D gain linear X", self.config)
        self._declare_and_fill_map("linear_x_sat", 1.0, "Saturation linear X", self.config)

        self._declare_and_fill_map("linear_y_p", 1.0, "P gain linear Y", self.config)
        self._declare_and_fill_map("linear_y_i", 0.0, "I gain linear Y", self.config)
        self._declare_and_fill_map("linear_y_d", 0.0, "D gain linear Y", self.config)
        self._declare_and_fill_map("linear_y_sat", 1.0, "Saturation linear Y", self.config)

        self._declare_and_fill_map("linear_z_p", 1.0, "P gain linear Z", self.config)
        self._declare_and_fill_map("linear_z_i", 0.0, "I gain linear Z", self.config)
        self._declare_and_fill_map("linear_z_d", 0.0, "D gain linear Z", self.config)
        self._declare_and_fill_map("linear_z_sat", 1.0, "Saturation linear Z", self.config)

        # Angular
        self._declare_and_fill_map("angular_x_p", 1.0, "P gain angular X (roll)", self.config)
        self._declare_and_fill_map("angular_x_i", 0.0, "I gain angular X (roll)", self.config)
        self._declare_and_fill_map("angular_x_d", 0.0, "D gain angular X (roll)", self.config)
        self._declare_and_fill_map("angular_x_sat", 3.0, "Saturation angular X", self.config)

        self._declare_and_fill_map("angular_y_p", 1.0, "P gain angular Y (pitch)", self.config)
        self._declare_and_fill_map("angular_y_i", 0.0, "I gain angular Y (pitch)", self.config)
        self._declare_and_fill_map("angular_y_d", 0.0, "D gain angular Y (pitch)", self.config)
        self._declare_and_fill_map("angular_y_sat", 3.0, "Saturation angular Y", self.config)

        self._declare_and_fill_map("angular_z_p", 1.0, "P gain angular Z (yaw)", self.config)
        self._declare_and_fill_map("angular_z_i", 0.0, "I gain angular Z (yaw)", self.config)
        self._declare_and_fill_map("angular_z_d", 0.0, "D gain angular Z (yaw)", self.config)
        self._declare_and_fill_map("angular_z_sat", 3.0, "Saturation angular Z", self.config)

        # Odometry frame flag
        self._declare_and_fill_map(
            "odom_vel_in_world", True, "Is odometry velocity supplied in world frame?", self.config)

        # Allow dynamic parameter updates
        self.add_on_set_parameters_callback(self.callback_params)

        # Create independent PID controllers
        self.create_pids(self.config)

        # ROS2 interfaces
        self.sub_cmd_vel = self.create_subscription(
            geometry_msgs.Twist, '/rexrov/cmd_vel', self.cmd_vel_callback, 10)
        self.sub_odometry = self.create_subscription(
            Odometry, '/rexrov/odom', self.odometry_callback, 10)
        self.pub_cmd_accel = self.create_publisher(
            geometry_msgs.Accel, '/rexrov/cmd_accel', 10)

    #==============================================
    def cmd_vel_callback(self, msg):
        self.get_logger().info(f"Received cmd_vel: linear={msg.linear}, angular={msg.angular}")
        self.v_linear_des = numpy.array([msg.linear.x, msg.linear.y, msg.linear.z])
        self.v_angular_des = numpy.array([msg.angular.x, msg.angular.y, msg.angular.z])

    #==============================================
    def odometry_callback(self, msg):
        self.get_logger().info("Received odometry message")

        if not bool(self.config):
            return

        v_linear = numpy.array([
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.linear.z
        ])
        v_angular = numpy.array([
            msg.twist.twist.angular.x,
            msg.twist.twist.angular.y,
            msg.twist.twist.angular.z
        ])

        if self.config['odom_vel_in_world']:
            xyzw_array = lambda o: numpy.array([o.x, o.y, o.z, o.w])
            q_wb = xyzw_array(msg.pose.pose.orientation)
            R_bw = transf.quaternion_matrix(q_wb)[0:3, 0:3].transpose()
            v_linear = R_bw.dot(v_linear)
            v_angular = R_bw.dot(v_angular)

        t = time_in_float_sec_from_msg(msg.header.stamp)

        # Compute acceleration per axis using independent PIDs
        a_linear = numpy.zeros(3)
        a_angular = numpy.zeros(3)

        # Linear axes
        for i in range(3):
            a_linear[i] = self.pid_linear[i].regulate(self.v_linear_des[i] - v_linear[i], t)

        # Angular axes
        for i in range(3):
            a_angular[i] = self.pid_angular[i].regulate(self.v_angular_des[i] - v_angular[i], t)

        # Publish acceleration command
        cmd_accel = geometry_msgs.Accel()
        cmd_accel.linear = geometry_msgs.Vector3(
            x=a_linear[0], y=a_linear[1], z=a_linear[2])
        cmd_accel.angular = geometry_msgs.Vector3(
            x=a_angular[0], y=a_angular[1], z=a_angular[2])
        self.pub_cmd_accel.publish(cmd_accel)

    #==============================================
    def callback_params(self, changes):
        for parameter in changes:
            self.config[parameter.name] = parameter.value
        self.create_pids(self.config)
        self.get_logger().warn("Parameters dynamically changed...")
        return SetParametersResult(successful=True)

    #==============================================
    def create_pids(self, config):
        # Create independent PIDs for 3 linear and 3 angular axes
        self.pid_linear = [
            PIDRegulator(config['linear_x_p'], config['linear_x_i'], config['linear_x_d'], config['linear_x_sat']),
            PIDRegulator(config['linear_y_p'], config['linear_y_i'], config['linear_y_d'], config['linear_y_sat']),
            PIDRegulator(config['linear_z_p'], config['linear_z_i'], config['linear_z_d'], config['linear_z_sat'])
        ]
        self.pid_angular = [
            PIDRegulator(config['angular_x_p'], config['angular_x_i'], config['angular_x_d'], config['angular_x_sat']),
            PIDRegulator(config['angular_y_p'], config['angular_y_i'], config['angular_y_d'], config['angular_y_sat']),
            PIDRegulator(config['angular_z_p'], config['angular_z_i'], config['angular_z_d'], config['angular_z_sat'])
        ]

    #==============================================
    def _declare_and_fill_map(self, key, default_value, description, cfg_map):
        param = self.declare_parameter(
            key, default_value,
            ParameterDescriptor(description=description))
        cfg_map[key] = param.value


#==============================================
def main():
    print('Starting VelocityControl.py')
    rclpy.init()
    try:
        sim_time_param = is_sim_time()
        node = VelocityControllerNode(
            'velocity_control',
            parameter_overrides=[sim_time_param])
        rclpy.spin(node)
    except Exception as e:
        print('Caught exception: ' + str(e))
    finally:
        rclpy.shutdown()
    print('Exiting')


if __name__ == '__main__':
    main()
