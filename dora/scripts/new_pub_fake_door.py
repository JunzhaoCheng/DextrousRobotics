import rospy
import tf2_ros
from geometry_msgs.msg import Point, Quaternion, PoseStamped, TransformStamped

"""
Publishes the input pose to /tf. frame is the name of the object that will be used in /tf
"""
def tf_broadcast(pose, frame, tf_puber):
    transform = TransformStamped()

    transform.header.stamp = rospy.Time.now()
    transform.header.stamp = pose.header.stamp
    transform.header.frame_id = pose.header.frame_id
    transform.child_frame_id = frame

    transform.transform.translation = pose.pose.position
    transform.transform.rotation = pose.pose.orientation
    tf_puber.sendTransform(transform)

if __name__ == '__main__':
    rospy.init_node('camera_processing', anonymous=True)

    # Initialize the TransformBroadcaster
    tf_puber = tf2_ros.TransformBroadcaster()

    # Set door locations (coordinates in the base_footprint frame)
    position_door_handle = Point(1.33, 0.26, -0.07)
    quaternion_door_handle = Quaternion(0.0, 0.0, 0.0, 1.0)
    position_door_hinge = Point(1.33, 0, -0.07)
    quaternion_door_hinge = Quaternion(0.0, 0.0, 0.0, 1.0)

    # Get door position in the new reference frame (base_footprint or base_link_ur10_inertia)
    door_handle_pose = PoseStamped()
    door_handle_pose.header.frame_id = "base_link_ur10_inertia" 
    door_handle_pose.pose.position = position_door_handle
    door_handle_pose.pose.orientation = quaternion_door_handle

    door_hinge_pose = PoseStamped()
    door_hinge_pose.header.frame_id = "base_link_ur10_inertia"
    door_hinge_pose.pose.position = position_door_hinge
    door_hinge_pose.pose.orientation = quaternion_door_hinge

    rate = rospy.Rate(10)  # 10 Hz broadcasting rate

    # Broadcast continuously
    while not rospy.is_shutdown():
        door_handle_pose.header.stamp = rospy.Time.now()
        door_hinge_pose.header.stamp = rospy.Time.now()
        tf_broadcast(door_hinge_pose, "door_hinge", tf_puber)
        tf_broadcast(door_handle_pose, "door_handle", tf_puber)
        rate.sleep()