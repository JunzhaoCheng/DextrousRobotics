#! /bin/bash

cd ..

git clone -b noetic https://github.com/rajath00/mir_robot.git

git clone -b melodic-devel https://github.com/rajath00/universal_robot.git

git clone -b ros1-legacy https://github.com/rajath00/realsense-ros.git

# git clone https://github.com/eric-wieser/ros_numpy.git

git clone https://github.com/rajath00/Universal_Robots_ROS_Driver.git

git clone https://github.com/ChalmersDextrousRobotics/dt_dora_moveit_config.git

sudo apt-get install ros-noetic-teleop-twist-keyboard

sudo apt-get install ros-noetic-moveit-commander

git clone https://github.com/rajath00/rg2_simulation.git

# git clone https://github.com/amir-yazdani/hrl-kdl.git
# cd hrl-kdl
# git checkout noetic-devel
# cd pykdl_utils
# python3 setup.py build
# sudo python3 setup.py install

# cd ..
# cd hrl_geom
# python3 setup.py build
# sudo python3 setup.py install

# cd ../..

# sudo apt-get install ros-noetic-urdf-parser-plugin
# sudo apt-get install ros-noetic-urdfdom-py

# git clone https://github.com/ros/kdl_parser.git

# sudo apt-get install build-essential cmake-curses-gui git subversion wget

# sudo apt-get install libopencv-dev libx11-dev liblapack-dev libeigen3-dev libv4l-dev \
#        libzbar-dev libpthread-stubs0-dev libjpeg-dev libpng-dev

# git clone https://github.com/lagadic/visp.git
# mkdir visp-build; cd visp-build
# cmake ../visp
# make -j$(nproc)
# cd ..

# git clone https://github.com/lagadic/vision_visp.git -b noetic

# sudo apt-get install libeigen3-dev libcppunit-dev
# sudo apt-get install python3-psutil python3-future
# git clone https://github.com/orocos/orocos_kinematics_dynamics.git
# cd orocos_kinematics_dynamics
# git submodule update --init

# cd python_orocos_kdl/pybind11/
# mkdir build
# cd build
# cmake ..
# sudo make install

# cd ../../../..

# git clone https://github.com/orocos-toolchain/orocos_toolchain.git --recursive

