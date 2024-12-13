from geometry_msgs.msg import Pose, PoseArray
from std_msgs.msg import Header  
import rospy
import geometry_msgs.msg
from geometry_msgs.msg import Pose, Point, Quaternion, TransformStamped, PoseStamped
import  tf2_ros       
import numpy as np
from rg2_control import *
from tf.transformations import quaternion_from_matrix


def estimate_door():
    '''Get the intial p0 , pe  where pe her e is the point on the handle, p0 is the handles point and rot  '''

    Pe_transform = tf_buffer.lookup_transform('base_link_ur10_inertia', 'door_handle', rospy.Time(0), rospy.Duration(1.0))
    pe = [Pe_transform.transform.translation.x, Pe_transform.transform.translation.y, Pe_transform.transform.translation.z]
    p0_transform = tf_buffer.lookup_transform('base_link_ur10_inertia', 'door_hinge', rospy.Time(0), rospy.Duration(1.0))
    p0 = [p0_transform.transform.translation.x, p0_transform.transform.translation.y, p0_transform.transform.translation.z]

    global global_orientation_xyz
    global position_z
    position_z = p0_transform.transform.translation.z
    global_orientation_xyz = [Pe_transform.transform.rotation.x, Pe_transform.transform.rotation.y, Pe_transform.transform.rotation.z]
    rot = get_rot_matrix(theta=np.pi/10)
    return pe, p0, rot


def get_rot_matrix(theta):
    R = np.array([[np.cos(theta), -np.sin(theta), 0, 0],
               [np.sin(theta),  np.cos(theta), 0, 0],
               [0, 0, 1, 0],
               [0, 0, 0, 1]])
    return R


def move_ee(pe, rot, first_time=False):
    header = Header()
    header.stamp = rospy.Time.now()
    header.frame_id = "base_link_ur10_inertia"

    pose = Pose()

    if first_time:
        pose.position.x = pe[0]
        pose.position.y = pe[1]
        pose.position.z = pe[2]
        pose.orientation.x = global_orientation_xyz[0]
        pose.orientation.y = global_orientation_xyz[1]
        pose.orientation.z = global_orientation_xyz[2]
        pose.orientation.w = 1

    else:
        pose.position.x = pe[0]
        pose.position.y = pe[1]
        pose.position.z = pe[2]

        # Convert rotation matrix to quaternion
        quaternion = quaternion_from_matrix(rot)
        pose.orientation.x = quaternion[0]
        pose.orientation.y = quaternion[1]
        pose.orientation.z = quaternion[2]
        pose.orientation.w = quaternion[3]

    pose_array_msg.poses.append(pose)
    pose_array_msg.header = header
    execute_wp_movement(pose_array_msg)


def execute_wp_movement(msg):
    for i in range(2):
        pub = rospy.Publisher('execute_wp_movement', geometry_msgs.msg.PoseArray , queue_size=10)
        pubViz = rospy.Publisher('viz_cal_wp', geometry_msgs.msg.PoseArray , queue_size=10)
        pubViz.publish(msg)
        pub.publish(msg)
        rospy.sleep(2)
    global pose_array_msg 
    pose_array_msg= PoseArray()


def get_ee_position():
    '''Get the end effector position (grasp_center) in our case, return as an array)'''
    ee_transform = tf_buffer.lookup_transform('base_link_ur10_inertia', 'grasp_center', rospy.Time(0), rospy.Duration(1.0))
    ee = ee_transform.transform.translation

    return [ee.x, ee.y, ee.z]
 

def get_force():
    force_msg = rospy.wait_for_message("/force_sensor_data", geometry_msgs.msg.Wrench, timeout=10.0)
    print(f'force msg is {force_msg}')
    return [force_msg.force.x, force_msg.force.y, force_msg.force.z]


def orthogonalize(r):
    R = np.array([[0, -1, 0],
               [1,  0, 0],
               [0,  0, 1]])
    return R @ r


class DoorOpeningTask:
	
    def __init__(self, initial_p0_estimate):
        self.p0_estimate = np.array(initial_p0_estimate)  # Hinge initial position
        self.delta_estimated_force_radial_integral = 0
        self.curr_vel = 0  # Current velocity

        self.alpha = alpha
        self.beta = beta
        self.gamma = gamma

        self.k_f = k_f
        self.k_I = k_I
        self.dt = dt
        
        self.desired_radial_force = desired_radial_force
        self.desired_tangent_v = desired_tangent_v
        

    def get_vel(self, pe, force):
        print(f'force is {force}')
        estimated_r = self.p0_estimate - pe
        estimated_r_normalized = estimated_r / np.linalg.norm(estimated_r)
        estimated_force_radial = np.dot(estimated_r_normalized, force)

        delta_estimated_force_radial = estimated_force_radial - self.desired_radial_force
        self.delta_estimated_force_radial_integral += self.dt * delta_estimated_force_radial
        force_feedback = delta_estimated_force_radial + self.beta * self.delta_estimated_force_radial_integral

        vref = -orthogonalize(estimated_r_normalized) * desired_tangent_v + alpha * estimated_r_normalized * force_feedback
        vref_without_force = -orthogonalize(estimated_r_normalized) * desired_tangent_v 

        print(f'vref is \n {vref} \n \n vref_without_force \n {vref_without_force}')
        #vref = np.cross(estimated_r_normalized, np.array([0, 0, 1])) * self.desired_tangent_v + self.alpha * estimated_r_normalized * force_feedback

        estimated_p0_dot = self.gamma / np.linalg.norm(estimated_r) * (self.k_f * delta_estimated_force_radial + self.k_I * self.delta_estimated_force_radial_integral) * self.curr_vel
        self.p0_estimate += estimated_p0_dot * self.dt
        self.curr_vel = np.linalg.norm(vref)
        return vref
    
    def not_complete(self):
        if delta_theta == np.pi/2:
            #task complete return false 
            return False
        else: 
            return True


delta_theta =  np.pi/30

#global varibles
pose_array_msg = PoseArray()

# Constants
alpha = 0.001
beta = 0.1
gamma = 0.5
k_f = 0.1
k_I = 0.05
dt = 0.1
desired_tangent_v = 0.5
desired_radial_force = 0.1


global_orientation_xyz = []

    
if __name__ == '__main__':

    # Initialize ROS node
    rospy.init_node('tf_listener_node')

    # Create TF buffer
    tf_buffer = tf2_ros.Buffer()
    rospy.sleep(2.0)

    # Create TF listener
    tf_listener = tf2_ros.TransformListener(tf_buffer)

    # Estimate door
    pe, p0, rot = estimate_door()

    # Move to door
    move_ee(pe,rot,first_time=True)
     
     # Close gripper
    ctrlPub = control_pub()
    rospy.sleep(1.)
    close_gripper(ctrlPub)

    # Wait for gripper to close (Use sensors instead)
    rospy.sleep(2.)

    # Control loop
    task = DoorOpeningTask(p0)
    while task.not_complete():

        # Update pe with the current end effector position
        pe = get_ee_position()

        # Read force
        force = get_force()

        # Calculate reference velocity
        vref = task.get_vel(pe, force)

        # Calculate new end effector position
        new_pe = pe  + (vref * dt) # may need adding a gain value here.
        new_rot = rot @ get_rot_matrix(delta_theta)  # Calculate new rotation

        # Move to the new position
        move_ee(new_pe, new_rot)  # Move to the new position
        rot = new_rot

    rospy.spin()