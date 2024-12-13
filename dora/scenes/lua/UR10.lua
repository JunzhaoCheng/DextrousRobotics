
function sysCall_init()
    --[[
        - Initializes UR10 arm link handles
        - Subscribes to the joint velocities of the UR10
        - Prepares Publisher to publish the joint states
        
        :param sub_JointStateCmd : Subscribes to the Joint velocities
        :type sub_JointStateCmd : std_msgs/Float64MultiArray
        :param pub_JointState: Publishes the joint states
        :type pub_JointState : sensor_msgs/JointState
        :param clockPub : Publishes the clock time as per the simulation run
        :type clockPub : rosgraph_msgs/Clock
    ]]--
    
    print('Getting joint handles')
    manipulator_Path = {
    "./shoulder_pan_joint",
    "./shoulder_lift_joint",
    "./elbow_joint",
    "./wrist_1_joint",
    "./wrist_2_joint",
    "./wrist_3_joint"}

    JoinHandles = {-1,-1,-1,-1,-1,-1}
    
    
   for i=1,6,1 do
     JoinHandles[i] = sim.getObject(manipulator_Path[i])
     sim.setObjectInt32Param(JoinHandles[i], sim.jointintparam_dynctrlmode, sim.jointdynctrl_velocity)
     
     print(sim.getObjectInt32Param(JoinHandles[i], sim.jointintparam_dynctrlmode))
      sim.setObjectInt32Param(JoinHandles[i] ,sim.jointintparam_dynvelctrltype,0)
      sim.setJointTargetVelocity(JoinHandles[i], 0.0)
    end
    
    vel=120
    accel=40
    jerk=80
    maxVel={vel*math.pi/180,vel*math.pi/180,vel*math.pi/180,vel*math.pi/180,vel*math.pi/180,vel*math.pi/180}
    maxAccel={accel*math.pi/180,accel*math.pi/180,accel*math.pi/180,accel*math.pi/180,accel*math.pi/180,accel*math.pi/180}
    maxJerk={jerk*math.pi/180,jerk*math.pi/180,jerk*math.pi/180,jerk*math.pi/180,jerk*math.pi/180,jerk*math.pi/180}


    print('Preparing publishers and subscribers')
    
    if simROS then
        sim.addLog(sim.verbosity_scriptinfos, "ROS interface was found")

    pub_JointState=simROS.advertise('/arm_joint_states', 'sensor_msgs/JointState',10)
    sub_JointStateCmd=simROS.subscribe('/move_robot/arm_vel', 'std_msgs/Float64MultiArray', 'joint_group_vel_controller_callback',10)
    
    sub_JointStateCmd_rviz=simROS.subscribe('/arm_joint_position', 'sensor_msgs/JointState', 'joint_states_callback',10)
    
     sub_position_control=simROS.subscribe('/robot/controller_update', 'std_msgs/Bool', 'joint_position_callback',10)


    clockPub = simROS.advertise('/clock','rosgraph_msgs/Clock',10)

    CamHandle=sim.getObjectHandle('/Cam')

    else
        sim.addLog(sim.verbosity_scripterrors, "ROS interface was not found. Cannot run.")
    end
    
    
    
    -- Setting a graph to visualize 3D end-effector path
    graph=sim.getObject('/Graph')
    objectPosX=sim.addGraphStream(graph,'object pos x','m',1)
    objectPosY=sim.addGraphStream(graph,'object pos y','m',1)
    objectPosZ=sim.addGraphStream(graph,'object pos z','m',1)
    objectPosZ=sim.addGraphStream(graph,'object pos z','m',1)
    local color = {0.5,0,0.5}
    sim.addGraphCurve(graph,'camera path',3,{objectPosX,objectPosY,objectPosZ},{0,0,0},'m by m',1,color,3)
    
end

function joint_position_callback(msg)
    
    print("recieving data")
    print(msg.data)
    
    if msg.data == true then
           for i=1,6,1 do
               if sim.getObjectInt32Param(JoinHandles[i], sim.jointintparam_dynctrlmode) ~=8 then 
                JoinHandles[i] = sim.getObject(manipulator_Path[i])
                 sim.setJointTargetVelocity(JoinHandles[i], 0.0)
                 
                 print(sim.getJointPosition(JoinHandles[i]))
                  end
            end
           for i=1,6,1 do
               if sim.getObjectInt32Param(JoinHandles[i], sim.jointintparam_dynctrlmode) ~=8 then 
                JoinHandles[i] = sim.getObject(manipulator_Path[i])
                 sim.setObjectInt32Param(JoinHandles[i], sim.jointintparam_dynctrlmode, sim.jointdynctrl_position)
                  end
            end
    elseif msg.data == false then
        for i=1,6,1 do
        if sim.getObjectInt32Param(JoinHandles[i], sim.jointintparam_dynctrlmode) ~=4 then
             JoinHandles[i] = sim.getObject(manipulator_Path[i])
              sim.setObjectInt32Param(JoinHandles[i], sim.jointintparam_dynctrlmode, sim.jointdynctrl_velocity)
                sim.setObjectInt32Param(JoinHandles[i] ,sim.jointintparam_dynvelctrltype,0)
              sim.setJointTargetVelocity(JoinHandles[i], 0.0)
              end 
            end
 end
end

function movCallback(config,vel,accel,handles)

    for i=1,#handles,1 do
        if sim.isDynamicallyEnabled(handles[i]) then
            sim.setJointTargetPosition(handles[i],config[i])
            sim.setJointTargetForce(handles[i], 1000)
        else    
            sim.setJointPosition(handles[i],config[i])
        end
    end
end

function moveToConfig(maxVel,maxAccel,maxJerk,targetConf)
    local currentConf={}
    for i=1,#JoinHandles,1 do
        currentConf[i]=sim.getJointPosition(JoinHandles[i])
    end
    sim.moveToConfig(-1,currentConf,nil,nil,maxVel,maxAccel,maxJerk,targetConf,nil,movCallback,JoinHandles)
    
    --print("current config", currentConf)
    --print("desired config",targetConf)
end


function joint_states_callback(msg)

        target_config={-1,-1,-1,-1,-1,-1}
        for i=1,6,1 do
            target_config[i] = msg.position[i]
            end

        moveToConfig(maxVel,maxAccel,maxJerk,target_config)
        
end



function joint_group_vel_controller_callback(msg)
    --[[
        Reads the joint velocities from topic '/robot/arm_vel' and sends them to the robot joints.
    ]]
    
    if (#msg.data == 6) then
        for i=1,6,1 do
            sim.setJointTargetVelocity(JoinHandles[i], msg.data[i])
        end
    end
end


function sysCall_actuation()
    --[[
    - Publishes the clock timing
    - Reads the joint states and publishes them
    ]]--

    if simROS then

        --publish clock
        simTime = sim.getSimulationTime()
        local msg =  {}
        msg['clock'] = simTime
        simROS.publish(clockPub,msg)
        
        timer = simTime
        -- Publish the status of all the robot joints:
        local vels = {0, 0, 0, 0, 0, 0}
        local pos = {0, 0, 0, 0, 0, 0}
        local effs = {0, 0, 0, 0, 0, 0}
        for i=1,6,1 do
            result,vels[i] = sim.getObjectFloatParameter(JoinHandles[i],2012)
            pos[i] = sim.getJointPosition(JoinHandles[i])
            effs[i] = sim.getJointForce(JoinHandles[i])
        end
        local msg_JointState = {}
        msg_JointState['header'] = { seq=0, stamp=simTime, frame_id=" " }
        msg_JointState['name'] = {'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'}
        msg_JointState['position'] = {pos[1], pos[2], pos[3], pos[4], pos[5], pos[6]}
        msg_JointState['velocity'] = {vels[1], vels[2], vels[3], vels[4], vels[5], vels[6]}
        msg_JointState['effort']   = {effs[1], effs[2], effs[3], effs[4], effs[5], effs[6]}
        simROS.publish(pub_JointState, msg_JointState)
    end

end

function sysCall_sensing()
    local pos=sim.getObjectPosition(CamHandle,-1)
    sim.setGraphStreamValue(graph,objectPosX,pos[1])
    sim.setGraphStreamValue(graph,objectPosY,pos[2])
    sim.setGraphStreamValue(graph,objectPosZ,pos[3])
    
end

function sysCall_cleanup()
    -- Following not really needed in a simulation script (i.e. automatically shut down at simulation end):
    print("The end")
    if simROS then
      simROS.shutdownPublisher(pub_JointState)
    end
end