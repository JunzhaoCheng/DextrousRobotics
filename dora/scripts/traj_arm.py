from __future__ import print_function
from six.moves import input
from  transform_interface import TransformInterface
import sys
import copy
import rospy
import moveit_commander
import moveit_msgs.msg
import geometry_msgs.msg
from geometry_msgs.msg import PoseStamped
import tf2_ros
import tf2_geometry_msgs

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

scale = 1.0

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
    print(f' wp_list is {wp_list} ')

    tf_inter= TransformInterface()
    t1 = tf_inter.lookup_numpy_transform('base_footprint','base_link_ur10_inertia')
    converted_poses = []

    for wp in wp_list:
        t2 = tf_inter.ros_pose_to_matrix4x4(wp)
        updated_wp = t1 @ t2
        converted_poses.append(tf_inter.matrix4x4_to_ros_pose(updated_wp))
    return converted_poses



# Callback function for receiving trajectory messages from CoppeliaSim
def traj_callback(traj_msg):
    waypoints = []

    # Extract waypoints from the trajectory message and transform 
    wp_l = [p for p in traj_msg.poses]
    wp_converted = transform_wp_points(wp_l)

    # Split the waypoints into two parts
    first_waypoint = wp_converted[0]
    rest_of_waypoints = wp_converted[1:]

    # Compute Cartesian path for the first waypoint only
    (first_plan, first_fraction) = move_group.compute_cartesian_path(
        [first_waypoint], 0.01, 0.0  # waypoints to follow, eef_step, jump_threshold
    )

    # Execute the Cartesian path for the first waypoint
    move_group.execute(first_plan, wait=True)

    # Call function for gripper here
    ctrlPub = control_pub()
    rospy.sleep(1.)
    close_gripper(ctrlPub)
    rospy.sleep(2.)
    

    # Compute Cartesian path for the rest of the waypoints
    (second_plan, second_fraction) = move_group.compute_cartesian_path(
        rest_of_waypoints, 0.01, 0.0  # waypoints to follow, eef_step, jump_threshold
    )

    # Display planned path in RViz for the second part of the trajectory
    display_trajectory = moveit_msgs.msg.DisplayTrajectory()
    display_trajectory.trajectory_start = robot.get_current_state()
    display_trajectory.trajectory.append(second_plan)
    display_trajectory_publisher.publish(display_trajectory)

    # Execute the Cartesian path for the rest of the waypoints
    move_group.execute(second_plan, wait=True)



# Subscribe to the '/traj' topic
#sub = rospy.Subscriber("/traj", geometry_msgs.msg.PoseArray, traj_callback)




# Wait for a message on the '/traj' topic with a timeout of 10 seconds
traj_msg = rospy.wait_for_message("/traj", geometry_msgs.msg.PoseArray, timeout=10.0)
if traj_msg:
    traj_callback(traj_msg)



rospy.spin()





