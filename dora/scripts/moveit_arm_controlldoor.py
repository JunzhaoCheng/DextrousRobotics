from __future__ import print_function
from transform_interface import TransformInterface
import sys
import rospy
import moveit_commander
import moveit_msgs.msg
import geometry_msgs.msg

from rg2_control import open_gripper, close_gripper, control_pub

try:
    from math import pi, tau, dist, fabs, cos
except:  # For Python 2 compatibility
    from math import pi, fabs, cos, sqrt

    tau = 2.0 * pi

    def dist(p, q):
        return sqrt(sum((p_i - q_i) ** 2.0 for p_i, q_i in zip(p, q)))


from std_msgs.msg import String
from moveit_commander.conversions import pose_to_list


moveit_commander.roscpp_initialize(sys.argv)
rospy.init_node("move_group_python_interface", anonymous=True)


robot = moveit_commander.RobotCommander()

scene = moveit_commander.PlanningSceneInterface()

group_name = "arm"
move_group = moveit_commander.MoveGroupCommander(group_name)

display_trajectory_publisher = rospy.Publisher(
    "/move_group/display_planned_path",
    moveit_msgs.msg.DisplayTrajectory,
    queue_size=20,
)

def transform_wp_points(wp_list):
    #print(f' wp_list is {wp_list} ')

    tf_inter= TransformInterface()
    t1 = tf_inter.lookup_numpy_transform('base_footprint','base_link_ur10_inertia')
    converted_poses = []

    for wp in wp_list:
        t2 = tf_inter.ros_pose_to_matrix4x4(wp)
        updated_wp = t1 @ t2
        converted_poses.append(tf_inter.matrix4x4_to_ros_pose(updated_wp))
        #print(f'converted is {converted_poses}')
    return converted_poses



# Callback function for receiving trajectory messages from CoppeliaSim
def move_with_wp(traj_msg):
    waypoints = []
    print("traj msg:")
    print(traj_msg)
    # Extract waypoints from the trajectory message and transform from basefoot print to base_link_inertia_ur10
    wp_l = [p for p in traj_msg.poses]
    wp_converted = transform_wp_points(wp_l)
    waypoints = wp_converted
    print("waypoints L:")
    print(wp_l)
    # Compute Cartesian path for the wp 
    (plan, fraction) = move_group.compute_cartesian_path(
        waypoints, 0.01, True  # waypoints to follow, eef_step, jump_threshold
    )

    # Execute the Cartesian path for the first waypoint
    move_group.execute(plan, wait=True)

    # Display planned path in RViz for the second part of the trajectory
    display_trajectory = moveit_msgs.msg.DisplayTrajectory()
    display_trajectory.trajectory_start = robot.get_current_state()
    display_trajectory_publisher.publish(display_trajectory)



#Wait for a message on the '/traj' topic with a timeout of 10 seconds
traj_msg = rospy.wait_for_message("/execute_wp_movement", geometry_msgs.msg.PoseArray, timeout=60.0)

traj_old = 0

#Only move once if same message is published multiple times  
while traj_msg != traj_old:
    move_with_wp(traj_msg)
    traj_old = traj_msg
    traj_msg = rospy.wait_for_message("/execute_wp_movement", geometry_msgs.msg.PoseArray, timeout=60.0)



rospy.spin()
