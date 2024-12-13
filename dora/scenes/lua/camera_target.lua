function sysCall_init()
--[[
    Initializes the ROS publishers.
    :param pub_Image: Publishes the RGB feed from the simulation camera
    :type pub_Image: sensor_msgs/Image
    :param pub_CameraInfo: Publishes the camera intrinsic parameters.
    :type pub_CameraInfo: sensor_msgs/CameraInfo
]]--

    CamHandle=sim.getObjectHandle('.')
    
    local camera_topic = '/camera/target/color/image_raw'
    local camera_info = '/camera/target/color/camera_info' 
    print('Preparing camera publishers and subscribers')
    if simROS then

    pub_CameraInfo=simROS.advertise(camera_info, 'sensor_msgs/CameraInfo')
    pub_Image=simROS.advertise(camera_topic, 'sensor_msgs/Image')
    simROS.publisherTreatUInt8ArrayAsString(pub_Image) -- treat uint8 arrays as strings (much faster, tables/arrays are kind of slow in Lua)

    else
        sim.addLog(sim.verbosity_scripterrors, "ROS interface was not found. Cannot run.")
    end

end

function sysCall_sensing()
    --[[
      Reads the vision sensor information, converts them into the corresponding ROS topic format and publishes them.
    ]]--

    if simROS then
        simTime = sim.getSimulationTime()
        
        timer = simTime
        -- Publish the image of the active vision sensor at each simulation step
        local data,w,h=sim.getVisionSensorCharImage(CamHandle)
        msg_Image = {}
        msg_Image['header']={seq=0, stamp=simROS.getTime(), frame_id="camera_color_optical_frame"}
        msg_Image['height']=h
        msg_Image['width']=w
        msg_Image['encoding']='rgb8'
        msg_Image['is_bigendian']=1
        msg_Image['step']=w*3
        msg_Image['data']=data
        simROS.publish(pub_Image, msg_Image)

        --Publish camera_info
        resolution = sim.getVisionSensorResolution(CamHandle)
        result,fov_angle = sim.getObjectFloatParameter(CamHandle, 1004);
        f_x = (resolution[1]/2.) / math.tan(fov_angle/2.);
        f_y = f_x
        u0 = resolution[1]/2
        v0 = resolution[2]/2
        local msg_CameraInfo = {}
        msg_CameraInfo['header']={seq=0,stamp=simTime, frame_id="camera_frame"}
        msg_CameraInfo['width'] = resolution[1];
        msg_CameraInfo['height'] = resolution[2];
        msg_CameraInfo['distortion_model'] = 'plumb_bob';
        msg_CameraInfo['D'] = {0, 0, 0, 0, 0, 0};
        msg_CameraInfo['K'] = {f_x, 0, u0, 0, f_y, v0, 0, 0, 1};
        msg_CameraInfo['R'] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        msg_CameraInfo['P'] = {f_x, 0, u0, 0, 0, f_y, v0, 0, 0, 0, 1, 0};
        simROS.publish(pub_CameraInfo, msg_CameraInfo)
    end
end


function sysCall_cleanup()
    -- Following not really needed in a simulation script (i.e. automatically shut down at simulation end):
    print("The end")
    if simROS then
        simROS.shutdownPublisher(pub_Image)
        simROS.shutdownPublisher(pub_CameraInfo)
    end
end