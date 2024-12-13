function sysCall_init()
    --[[
    - Subscribes to the Base linear and angular velocities
    - Initializes the handles for the left and right wheels
    
    :param mobile_sub_cmd : Subscribes to the base velocities
    :type mobile_sub_cmd : geometry_msgs/Twist
    ]]--
    if simROS then

        sim.addLog(sim.verbosity_scriptinfos, "ROS interface was found")
        mobile_sub_cmd = simROS.subscribe("/move_robot/mir_vel", "geometry_msgs/Twist", "get_cmd_vel")
        simROS.subscriberTreatUInt8ArrayAsString(mobile_sub_cmd)

        left_wheel = sim.getObject("./MiR__base_left_wheel_joint")
        right_wheel = sim.getObject("./MiR__base_right_wheel_joint")
    end
    
    wheel_path = {"./MiR__base_left_wheel_joint","./MiR__base_right_wheel_joint"}
    JoinHandles = {-1,-1,}
    for i=1,2,1 do
     JoinHandles[i] = sim.getObject(wheel_path[i])
     sim.setObjectInt32Param(JoinHandles[i], sim.jointintparam_dynctrlmode, sim.jointdynctrl_velocity)
      sim.setObjectInt32Param(JoinHandles[i] ,sim.jointintparam_dynvelctrltype,0)
      sim.setJointTargetVelocity(JoinHandles[i], 0.0)
    end
    
end



function get_cmd_vel(Twist)
    --[[
    - Converts the Linear and angular velocities of base to wheel velocities
    - Send the wheel velocities to the respective wheel joints.
    ]]--
    
    --print("Twist",Twist)
    
    d = 2.2260e-01 --Wheel base
    velL = Twist.linear.x - (Twist.angular.z * d) 
    velR = Twist.linear.x + (Twist.angular.z * d) 

    radius = 1.2498e-01/2 -- radius of the wheels
    wL = velL / radius
    wR = velR / radius

    l = sim.setJointTargetVelocity(left_wheel, wL)
    r = sim.setJointTargetVelocity(right_wheel, wR)
    
end       

function sysCall_cleanup()
    -- do some clean-up here
end
