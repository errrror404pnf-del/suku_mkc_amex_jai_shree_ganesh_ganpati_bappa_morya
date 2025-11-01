#!/usr/bin/env python3

import os
import sys
import time
import select
import termios
import tty
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from plankton_utils.time import is_sim_time

from std_msgs.msg import Header
from geometry_msgs.msg import Quaternion

class KeyboardPoseTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_pose_teleop')

        # Terminal settings
        self.settings = termios.tcgetattr(sys.stdin)

        # Pose state
        self.pose = PoseStamped()
        self.pose.pose.position.x = 0.0
        self.pose.pose.position.y = 0.0
        self.pose.pose.position.z = 0.0
        self.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

        # Increment settings
        self.increment = 0.1
        self.z_increment = 0.05

        # Publisher
        self.pub_pose = self.create_publisher(PoseStamped, 'cmd_pose', 10)

        # Display instructions
        self._print_help()

        # Timer to check keyboard input
        self.create_timer(1.0 / 20.0, self._keyboard_loop)

    def _print_help(self):
        msg = """
Control Target Pose (Position Only):
-----------------------------------
W/S : Move forward/backward (X axis)
A/D : Move left/right (Y axis)
X/Z : Move up/down (Z axis)

1   : Reset position to origin
CTRL-C to quit
"""
        print(msg)

    def _get_key(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        key = sys.stdin.read(1) if rlist else ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def _keyboard_loop(self):
        key = self._get_key()

        if key == 'w':
            self.pose.pose.position.x += self.increment
        elif key == 's':
            self.pose.pose.position.x -= self.increment
        elif key == 'a':
            self.pose.pose.position.y += self.increment
        elif key == 'd':
            self.pose.pose.position.y -= self.increment
        elif key == 'x':
            self.pose.pose.position.z += self.z_increment
        elif key == 'z':
            self.pose.pose.position.z -= self.z_increment
        elif key == '1':
            self.pose.pose.position.x = 0.0
            self.pose.pose.position.y = 0.0
            self.pose.pose.position.z = 0.0
        elif key == '\x03':  # Ctrl+C
            self.get_logger().info('Keyboard interrupt detected. Shutting down...')
            rclpy.shutdown()
            return

        # Set header and publish
        self.pose.header = Header()
        self.pose.header.stamp = self.get_clock().now().to_msg()
        self.pose.header.frame_id = "base_link"  # Adjust frame if needed

        self.pub_pose.publish(self.pose)

def main(args=None):
    rclpy.init(args=args)

    sim_time_param = is_sim_time()
    node = KeyboardPoseTeleop()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()