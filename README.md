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

