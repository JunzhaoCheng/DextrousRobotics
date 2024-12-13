#!/usr/bin/env python

import rospy
from std_msgs.msg import Int32
from time import sleep

def open_gripper(pub):
    msg = Int32()
    msg.data = 1
    pub.publish(msg)
    rospy.loginfo("Gripper is opening...")

def close_gripper(pub):
    msg = Int32()
    msg.data = 0
    pub.publish(msg)
    rospy.loginfo("Gripper is closing...")

def control_pub():
    control_pub = rospy.Publisher('gripper_control', Int32, queue_size=10)
    rate = rospy.Rate(0.1)  # Adjust the rate as needed

    return control_pub