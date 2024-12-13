#include "ros/ros.h"
#include "std_msgs/Int32.h"




void openGripper(ros::Publisher &pub) {
    // Create an Int32 message
    std_msgs::Int32 msg;

    // Set the data of the message to 1 to indicate that the gripper should open
    msg.data = 1;

    // Publish the message
    pub.publish(msg);

    // Log a message indicating that the gripper is being opened
    ROS_INFO("Gripper is opening...");
}

void CloseGripper(ros::Publisher &pub) {
    // Create an Int32 message
    std_msgs::Int32 msg;

    // Set the data of the message to 0  to indicate that the gripper should close
    msg.data = 0;

    // Publish the message
    pub.publish(msg);

    // Log a message indicating that the gripper is being closed 
    ROS_INFO("Gripper is closing...");
}


int main(int argc, char **argv) {
    // Initialize ROS node
    ros::init(argc, argv, "gripper_controller");

    // Create a node handle
    ros::NodeHandle nh;

    // Create a publisher with topic name "RG2_open" and message type Int32, saves 10 msges 
    ros::Publisher pub = nh.advertise<std_msgs::Int32>("RG2_open", 10);
    while (ros::ok())
    {
    // Call the openGripper function to open the gripper
    openGripper(pub);

    // Sleep for a while to allow the gripper to open (if necessary)
    ros::Duration(10.0).sleep();
    
    
    // Call the CloseGripper function to close the gripper
    CloseGripper(pub);

    ros::Duration(10.0).sleep();

    }

    return 0;
}


