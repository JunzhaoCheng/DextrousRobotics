#! /usr/bin/env python

import rospy
from dora.srv import *

if __name__ == "__main__":

    print('='*80)
    rospy.wait_for_service('/get_manipulator_info')
    try:
        service_call = rospy.ServiceProxy('/get_manipulator_info', ManipulatorInfo)
        request = ManipulatorInfoRequest()
        response = service_call(request)
        print(response)
    except rospy.ServiceException as e:
        print("Service call failed: %s"%e)
    print()
    print()

    print('='*80)
    rospy.wait_for_service('/get_manipulator_state')
    try:
        service_call = rospy.ServiceProxy('/get_manipulator_state', ManipulatorState)
        request = ManipulatorStateRequest()
        response = service_call(request)
        print(response)
    except rospy.ServiceException as e:
        print("Service call failed: %s"%e)
    print()
    print()
    '''
    rospy.sleep(2.0)
    request = JointSpaceGoalRequest()
    # request.joint_goal = [0, -1.570796327, 1.570796327, -1.570796327, -1.570796327, -0.785398163] # init
    # request.joint_goal = [2.0481, -1.9092, -1.9266, 4.1309, 2.3952, -0.5901] # good pos 1
    # request.joint_goal = [2.5341, -1.6315, -1.9960, 4.6169, 2.28, 0] # good pos 2
    # request.joint_goal = [2.5341, -2.3258, -1.2323, 3.9226, 2.3, -0.5901] # good pos 3
    # request.joint_goal = [3.0895, -1.7, -1.57, 4.3, 1.84, -0.5901] # good pos 4
    # request.joint_goal = [3.5069, -1.7, -1.4, 4.2, 1.6, -0.5901] # good pos 5
    # request.joint_goal = [0.559, -1.562, 2.4125, -2.059, 3.6, 4.187] # good pos 6
    request.joint_goal = [0, -1.57, 1.57, -1.570796327, -1.570796327, -0.785398163] # new init
    
    # request.joint_goal = [-0.321614613273687, 0.127137923513847, -1.0147827428182, -2.25211187576829, 0.722228382886882, 1.47045645114117]

    print('='*80)
    print(response.joint_position_list)
    print(request.joint_goal)
    rospy.wait_for_service('/send_joint_space_goal')
    try:
        service_call = rospy.ServiceProxy('/send_joint_space_goal', JointSpaceGoal)
        response = service_call(request)
        print(response)
    except rospy.ServiceException as e:
        print("Service call failed: %s"%e)
    print()
    print()
    '''
    rospy.sleep(2.0)
    request = PoseGoalRequest()
    # Goal in 'world' frame

    request.goal.position.x = 0.13587910082559704
    request.goal.position.y = 0.043152696855033326
    request.goal.position.z = 0.6772615197074141
    request.goal.orientation.x = 0.7074163606823892
    request.goal.orientation.y = 0.706632908593592
    request.goal.orientation.z = 0.014606603519341793
    request.goal.orientation.w = 0.004321141640017159
    # [4.976665019989014, -1.6190112272845667, -1.5598810354815882, -1.503857437764303, 1.5518507957458496, 3.4261181354522705]
    
    """
    request.goal.position.x = -0.33871
    request.goal.position.y = -1.1827
    request.goal.position.z = -2
    request.goal.orientation.x = 0.49571
    request.goal.orientation.y = 0.48961
    request.goal.orientation.z = 0.50428
    request.goal.orientation.w = 0.51015
    """
    print('='*80)
    print(request)
    rospy.wait_for_service('/send_pose_goal')
    try:
        service_call = rospy.ServiceProxy('/send_pose_goal', PoseGoal)
        response = service_call(request)
        print(response)
    except rospy.ServiceException as e:
        print("Service call failed: %s"%e)
    print()
    print()
