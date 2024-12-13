#! /usr/bin/env python


from dora.gripper_interface import GripperInterface
import rospy
import time
import argparse
from std_msgs.msg import Bool

if __name__ == "__main__":
    # parser = argparse.ArgumentParser(description='A test program.')
    # parser.add_argument("-s", "--sim", "--simulating", help="Choose whether to control real or simulated gripper", action="store_true")
    # args = parser.parse_args()

    rospy.init_node('test_transform_interface')
    gripper_pub = rospy.Publisher(
            "/rg2_gripper_sim/gripper_close", Bool, queue_size=1
        )
    
    close_gripper = Bool()

    # close_gripper.data = False
    # gripper_pub.publish(close_gripper)
    # g = GripperInterface(topic_name = '/rg2_gripper/gripper_action', sim=args.sim)
    time.sleep(20.0)

    # open the gripper
    print('-' * 80)
    print('Open the gripper')
    # g.open()
    close_gripper.data = False
    gripper_pub.publish(close_gripper)
    time.sleep(5.0)


    # close the gripper
    print('-' * 80)
    print('Close the gripper')
    # g.close()
    close_gripper.data = True
    gripper_pub.publish(close_gripper)
    time.sleep(20.0)

    # open the gripper
    # print('-' * 80)
    # print('Open the gripper')
    # close_gripper.data = False
    # gripper_pub.publish(close_gripper)
    # time.sleep(10.0)
    # g.open()
