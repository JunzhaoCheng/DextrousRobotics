#! /usr/bin/env python3

from ros_python_interface_new.gripper_interface import GripperInterface
import rospy
import time
import argparse

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description='A test program.')
    parser.add_argument("-s", "--sim", "--simulating", help="Choose whether to control real or simulated gripper", action="store_true")
    args = parser.parse_args()

    rospy.init_node('test_transform_interface')
    g = GripperInterface(topic_name = '/rg2_gripper/gripper_action', sim=args.sim)

    # close the gripper
    print('-' * 80)
    print('Close the gripper')
    g.close()
