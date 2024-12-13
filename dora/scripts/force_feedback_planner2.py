from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from std_msgs.msg import Header  
import rospy
import geometry_msgs.msg

import  tf2_ros       
import numpy as np
tf_buffer = None # Create TF buffer
tf_listener = None
from rg2_control import *




#global varibles
pose_array_msg = PoseArray()
global position_Z
first_time = True

# Constants
alpha = 0.001
beta = 0.1
gamma = 0.5
k_f = 0.1
k_I = 0.05
dt = 0.3
desired_tangent_v = 0.5
desired_radial_force = 0.1


global_orientation_xyz = []

def orthogonalize(r):
    R = np.array([[0, -1, 0],
               [1,  0, 0],
               [0,  0, 1]])
    return R @ r

def get_rot_matrix(theta):
    R = np.array([[np.cos(theta), -np.sin(theta), 0, 0],
               [np.sin(theta),  np.cos(theta), 0, 0],
               [0, 0, 1, 0],
               [0, 0, 0, 1]])
    return R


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

        vref = orthogonalize(estimated_r_normalized) * desired_tangent_v + alpha * estimated_r_normalized * force_feedback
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

	
def get_ee_position():
    '''Get the end effector position (grasp_center) in our case, return as an array)'''
    ee_transform = tf_buffer.lookup_transform('base_link_ur10_inertia', 'grasp_center', rospy.Time(0), rospy.Duration(1.0))
    #print(f'Pe is {ee_transform}')

    ee = ee_transform.transform.translation
   # print(f'ee is {ee.x}')

    return [ee.x, ee.y, ee.z]
    #except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
    #    rospy.logerr(f'Error while looking up transform: {e}')
    #    return None

    

def estimate_door():
    '''Get the intial p0 , pe  where pe her e is the point on the handle, p0 is the handles point and rot  '''
    Pe_transform = tf_buffer.lookup_transform('base_link_ur10_inertia', 'door_handle', rospy.Time(0), rospy.Duration(5.0))
    #print(f'Pe is {Pe_transform}')

    pe = [Pe_transform.transform.translation.x, Pe_transform.transform.translation.y, Pe_transform.transform.translation.z]


    p0_transform = tf_buffer.lookup_transform('base_link_ur10_inertia', 'door_hinge', rospy.Time(0), rospy.Duration(5.0))

    p0 = [p0_transform.transform.translation.x, p0_transform.transform.translation.y, p0_transform.transform.translation.z]

    # Work with out vincent
    # traj_msg = rospy.wait_for_message("/traj", geometry_msgs.msg.PoseArray, timeout=10.0)

    # wp_init = [pose.position for pose in traj_msg.poses]

    # pe = [wp_init[0].x, wp_init[0].y, wp_init[0].z]

    # p0 = [wp_init[1].x,wp_init[1].y, wp_init[1].z]
    # rot = get_rot_matrix(delta_theta)
    print("Door handle:")
    print(pe)
    print("Door Hinge:")
    print(p0)
    # TODO: fix rot
    global global_orientation_xyz
    global position_z
    position_z = p0_transform.transform.translation.z
    global_orientation_xyz = [Pe_transform.transform.rotation.x, Pe_transform.transform.rotation.y, Pe_transform.transform.rotation.z, Pe_transform.transform.rotation.w]

    rot = get_rot_matrix(theta=np.pi/10)

  #  rot = np.array([traj_msg.poses[0].orientation.x, traj_msg.poses[0].orientation.y, traj_msg.poses[0].orientation.z])
    #print(f'rot is {rot} ')
    #print(f'pe {pe}')
    #print(f'po = {p0}')
    #print(f'global_orientation_xyz{global_orientation_xyz}' )

    return pe, p0, rot


       
from tf.transformations import quaternion_from_matrix

def move_ee(pe, rot):
    global first_time
    header = Header()
    header.stamp = rospy.Time.now()
    header.frame_id = "base_link_ur10_inertia"

    pose = Pose()
    if first_time == True:
        pose.position.x = pe[0]
        pose.position.y = pe[1]
        pose.position.z = position_z
        pose.orientation.x = global_orientation_xyz[0]
        pose.orientation.y = global_orientation_xyz[1]
        pose.orientation.z = global_orientation_xyz[2]
        pose.orientation.w = global_orientation_xyz[3]

        #pose_array_msg.poses.append(pose)
        #pose_array_msg.header = header
        #print("Pose Waypoint first")
        #print(pose_array_msg)
        first_time = False
    else:
        pose.position.x = pe[0]
        pose.position.y = pe[1]
        pose.position.z = pe[2]

        # Print the shape of the rotation matrix
        #print("Shape of rot matrix:", rot.shape)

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
    print('i am now pub to viz')
    for i in range(2):
        pub = rospy.Publisher('execute_wp_movement', geometry_msgs.msg.PoseArray , queue_size=10)
        pubViz = rospy.Publisher('viz_cal_wp', geometry_msgs.msg.PoseArray , queue_size=10)
        tf_puber = tf2_ros.TransformBroadcaster()
        transform = TransformStamped()
        transform.header = msg.header
        transform.header.stamp = rospy.Time.now()
        transform.transform.translation = msg.poses[0].position
        transform.transform.rotation = msg.poses[0].orientation
        transform.child_frame_id = "test_pose"
        print(transform)
        tf_puber.sendTransform(transform)

        pubViz.publish(msg)
        pub.publish(msg)
        rospy.sleep(2)
    global pose_array_msg 
    pose_array_msg= PoseArray()
 


def get_force():
    force_msg = rospy.wait_for_message("/force_sensor_data", geometry_msgs.msg.Wrench, timeout=10.0)
    print(f'force msg is {force_msg}')
    return [force_msg.force.x, force_msg.force.y, force_msg.force.z]


delta_theta = - np.pi/30


    
if __name__ == '__main__':
    rospy.init_node('tf_listener_node')  # Initialize ROS node
    tf_buffer = tf2_ros.Buffer()  # Create TF buffer
    rospy.sleep(2.0)
    tf_listener = tf2_ros.TransformListener(tf_buffer)  # Create TF listener
    pe, p0, rot = estimate_door()
    print('i fetched estimate door')
    move_ee(pe,rot)
    print(f' rot is {rot}')
     
     # Call function for gripper here
    ctrlPub = control_pub()
    rospy.sleep(1.)
    close_gripper(ctrlPub)
    rospy.sleep(2.) #wait for gripper to close

    task = DoorOpeningTask(p0)
    while task.not_complete():
        pe = get_ee_position()  # Update pe with the current end effector position
        rospy.sleep(2)
        force = get_force() 
        vref = task.get_vel(pe, force)
        new_pe = pe  + (vref * dt) # may need adding a gain value here.
        #new_pe = pe + np.array([-0.01, -0.02, 0])  # Calculate new position based on velocity reference
        new_rot = rot @ get_rot_matrix(delta_theta)  # Calculate new rotation

        #rot_pe = np.dot(rot, pe)

       # print(f'new rot is \n{new_rot} \n\n')

       # print(f'rot is \n {rot}')
        move_ee(new_pe, new_rot)  # Move to the new position
        rot = new_rot
      #  print(f'Pe is \n {pe} \n Vref is \n {vref} \n new PE is {new_pe} dt is {dt}')

        

    




    rospy.spin()
    


