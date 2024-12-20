## Steps to run navigation

#### 1. Start roscore
Terminal 1:
```
roscore
```
#### 2. Open up the scene in CoppeliaSim and run the simulation
Terminal 2: (inside the CoppeliaSim install directory)
```
./coppeliaSim.sh ~/catkin_ws/src/(SSY226Project6)/dora/scenes/Open_sesame.ttt
(Open UR10 script and change line 82 to the python script you want to execute: pythonScriptPath = "/home/chalmers-robotics/catkin_ws/src/dora/scripts/open_sesame.py") 
```

#### 3. Run Rviz
Terminal 3:
```
roslaunch dora simulation_moveit.launch
```
1. Open the motion planning window. (make sure the simulation is running when you open this.)
2. Plan different configurations in the Planning or Joints Tab and execute them to visualize the same trajectories in the simulation.
3. At the same time, control the base using keyboard.
   https://wiki.ros.org/stdr_simulator/Tutorials/Teleop%20with%20teleop_twist_keyboard
