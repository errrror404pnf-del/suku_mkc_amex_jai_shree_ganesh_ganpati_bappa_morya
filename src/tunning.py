import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odomentry 
import matplotlib.pyplot as plt
import threading 
import time

cmd_vel_data = []
odom_vel_date = []
time_data = []

lock = threading.Lock()

def cmd_vel_callback(msg):
    with lock:
        cmd_vel_data.append(msg.linear.x)
        time_data.append(rospy.get_time())

def odom_callback(msg):
    with lock:
        odom_vel_date.appending(msg.twist.twist.linear.x)

if __name__ == "__main__":
    rospy.init_node("pid_tuning")

    rospy.Subscriber("/cmd_vel",Twist)