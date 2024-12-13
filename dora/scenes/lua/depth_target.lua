function sysCall_init()
--[[
    Initializes the ROS publishers.
    :param pub_Depth: Publishes the Depth feed from the simulation camera
    :type pub_Depth: sensor_msgs/Image
    :param pub_CameraInfo: Publishes the camera intrinsic parameters.
    :type pub_CameraInfo: sensor_msgs/CameraInfo
    :param pub_tMc : Publishes the pose of the target camera wrt the Table.
    :type pub_tMc: geometry_msgs/Pose
]]--

    DepthHandle=sim.getObjectHandle('.')
    tableHandle = sim.getObjectHandle('/icp')
    local depth_topic = '/camera/target/aligned_depth_to_color/image_raw'
    local camera_info = '/camera/target/aligned_depth_to_color/camera_info'
    
    print('Preparing depth publishers and subscribers')
    if simROS then

    pub_CameraInfo=simROS.advertise(camera_info, 'sensor_msgs/CameraInfo')
    pub_Depth=simROS.advertise(depth_topic, 'sensor_msgs/Image')
    pub_tMc=simROS.advertise('/transform/tMc', 'geometry_msgs/Pose',10)

    else
        sim.addLog(sim.verbosity_scripterrors, "ROS interface was not found. Cannot run.")
    end

end

function sysCall_sensing()
    --[[
      Reads the depth sensor information, converts them into the corresponding ROS topic format and publishes them.
      Reads the relative pose of the camera wrt Table and publishes them.
    ]]--

    if simROS then
        local res, nearClippingPlane = sim.getObjectFloatParameter(DepthHandle,sim.visionfloatparam_near_clipping)
        
        local res, farClippingPlane = sim.getObjectFloatParameter(DepthHandle,sim.visionfloatparam_far_clipping)
        depth_raw_image = (farClippingPlane*nearClippingPlane)
        local pos={0,0}
        local size={0,0}
        local options=1
        depth_resolution = {}

        depth, depth_resolution=sim.getVisionSensorDepth(DepthHandle,options,pos,size)
        nearClippingPlane=nearClippingPlane*1000 -- we want mm
        farClippingPlane=farClippingPlane*1000 -- we want mm

        depth = sim.unpackUInt8Table(depth)
        msg_Image = {}
        msg_Image['header']={seq=0, stamp=simTime, frame_id="camera_depth_optical_frame"}
        msg_Image['height']=depth_resolution[2]
        msg_Image['width']=depth_resolution[1]
        msg_Image['encoding']='32FC1'
        msg_Image['is_bigendian']=0
        msg_Image['step']=depth_resolution[1]*4
        msg_Image['data']=depth

        simROS.publish(pub_Depth, msg_Image)

        --Publish camera_info
        local resol = {depth_resolution[1], depth_resolution[2]}
        local fov_angle = 0
        resolution = sim.getVisionSensorResolution(DepthHandle)
        result,fov_angle = sim.getObjectFloatParameter(DepthHandle, 1004);
        f_x = (resolution[1]/2.) / math.tan(fov_angle/2.);
        u0 = depth_resolution[1]/2
        v0 = depth_resolution[2]/2
        f_y = f_x
        local msg_CameraInfo = {}
        msg_CameraInfo['header']={seq=0,stamp=simTime, frame_id="camera_depth_optical_frame"}
        msg_CameraInfo['width'] = resolution[1];
        msg_CameraInfo['height'] = resolution[2];
        msg_CameraInfo['distortion_model'] = 'plumb_bob';
        msg_CameraInfo['D'] = {0, 0, 0, 0, 0, 0};
        msg_CameraInfo['K'] = {f_x, 0, u0, 0, f_y, v0, 0, 0, 1};
        msg_CameraInfo['R'] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        msg_CameraInfo['P'] = {f_x, 0, u0, 0, 0, f_y, v0, 0, 0, 0, 1, 0};
        simROS.publish(pub_CameraInfo, msg_CameraInfo)
        
        
        --Publish Camera Pose
        local position = sim.getObjectPosition(DepthHandle, tableHandle)
        local quaternion = sim.getObjectQuaternion(DepthHandle, tableHandle)
        msg_tMc = {}
        msg_tMc['position'] = {x=position[1], y=position[2], z=position[3]}
        msg_tMc['orientation'] = {x=quaternion[1], y=quaternion[2], z=quaternion[3], w=quaternion[4]}

        
        simROS.publish(pub_tMc,msg_tMc)
    end
end

function sysCall_cleanup()
    -- Following not really needed in a simulation script (i.e. automatically shut down at simulation end):
    print("The end")
    if simROS then
        simROS.shutdownPublisher(pub_Depth)
        simROS.shutdownPublisher(pub_CameraInfo)
    end
end