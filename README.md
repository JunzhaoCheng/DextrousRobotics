## Steps to run navigation

#### 1. Start roscore
Terminal 1:
```
roscore
```
#### 2. Open up the scene in CoppeliaSim and run the simulation
Terminal 2: (inside the CoppeliaSim install directory)
```
./coppeliaSim.sh ~/catkin_ws/src/dora/scenes/VS_scene_maze_w_door.ttt
```
#### 3. Localization
Terminal 3:
```
roslaunch dependencies fake_localization.launch delta_x:=-7.5 delta_y:=-7.5 delta_yaw:=3.14159
```
#### 4. CoppeliaSim Broadcaster
Terminal 4:
```
rosrun dependencies ctf_broadcaster
```
#### 5. goaltransformer
Terminal 5:
```
rosrun dependencies goaltransforms
```
#### 6. Navigation node
Terminal 6:
```
roslaunch my_move_base maze_nav.launch
```
#### 7. Run Rviz
Terminal 7:
```
roslaunch dora simulation_moveit.launch
```
#### 8. For using Teleop (optional)
Terminal 8:
```
roslaunch dora teleop_sim.launch
```

