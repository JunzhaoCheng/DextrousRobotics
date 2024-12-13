0. Install ROS noetic. Check http://wiki.ros.org/noetic/Installation

1. Create a catkin workspace

```bash
mkdir ~/catkin_ws
cd ~/catkin_ws
```

2. Activate the Python `virtualenv` if required.

3. Create a src folder inside the workspace and clone the repository

```bash
mkdir src

cd src && git clone https://github.com/ChalmersDextrousRobotics/dora.git
```

4. Go into the repository and run the install file.

```bash
cd dora
./checkout.sh
```

5. Source the underlaying noetic

```bash
source /opt/ros/noetic/setup.bash
```

6. After all the repositories have been checked out, go to the root of the catkin_ws, install ros dependencies if any,and build all the packages.

```bash
cd ~/catkin_ws

sudo apt-get install python3-rosdep

rosdep install --from-paths src --ignore-src -r -y

catkin build
```

7. Source the workspace

```bash
 source ~/catkin_ws/devel/setup.bash
```

(Optional)
Add the following line to the .bashrc file to automatically source the workspace in every new terminal

```bash
source ~/<Workspace name>/devel/setup.bash
```

### Simulation software:

1. Download [Coppeliasim](https://www.coppeliarobotics.com/downloads)
2. Add the path of the **Lua** files for Coppeliasim to find:
   - Add the path of `dora/scenes/lua` in the file _system/usrset.txt_ under variable *additionalLuaPath*
   - If the file is not present, Launch coppeliasim with the command `./coppeliaSim.sh` and it will get generated.
   - The location of file _usrset.txt_ can be queried via `sim.getStringParam(sim.stringparam_usersettingsdir)` in the Coppeliasim command prompt
   - Reference : https://www.coppeliarobotics.com/helpFiles/en/scriptEditor.htm

### Simulation:

1. Run `roscore`.
2. Open another terminal and launch Coppeliasim. Open `VS_scene_moveit.ttt` from `dora/scenes`.
3. Launch file `simulation_moveit.launch` to launch move it and visualize different robot trajectories using the motion planning API.
4. Launch file `teleop_sim.launch` to control robot with keyboard.

Example:

#### Terminal 1:

```bash
roscore
```

#### Terminal 2: (inside the CoppeliaSim install directory)

```bash
./coppeliaSim.sh ~/catkin_ws/src/dora/scenes/VS_scene_moveit.ttt
```

Run the simulation.

#### Terminal 3:

```bash
roslaunch dora simulation_moveit.launch
```

1. Open the motion planning window. (make sure the simulation is running when you open this.)
2. Plan different configurations in the Planning or Joints Tab and execute them to visualize the same trajectories in the simulation.
3. At the same time, control the base using keyboard.
   https://wiki.ros.org/stdr_simulator/Tutorials/Teleop%20with%20teleop_twist_keyboard

#### Terminal 4:

For moving mobile base

```bash
roslaunch dora teleop_sim.launch
```

For testing manipulator interface

```bash
python test_manipulator_interface.py
```

### Real Robot Connection:

Firstly, there are quite a few steps to do before you start using the robot.

1. Make sure that MiR is fully charged, the cable to charge should be near the robot (it has a blue end) and the outlet is in the back right corner of MiR. Usually takes about 2-3 hours to charge fully.
   To turn on the MiR, you first have to twist the knob to the right, on the front left corner. This is hidden so you'll have to get on your knees if you have never done this step before to know exactly where this is. This is not the end of the startup process however!
2. Grab the tablet from the side of the control box. This is for the UR10 but it is neccessary in this step. Turn it on.
3. Once it is done, you'll see a few popups either talking about initialization not being done or the emergency stop button being pressed. Ignore those for now (i.e. press not now). Go to program robot, the press on the tab that says "I/O".
4. Once you've reached here, you should see a lot of buttons that can be pressed. Bottom left of the screen is a section called Configurable Output. Press on the button that has the number 0. You should hear a slight click from the inside of the control box
5. You should see a button flashing blue on the front of the box. Press that too. You should hear a louder click now. Once this is done, press on the coloured light on the very top.
6. Here, you might see a few different things, usually the robot has already booted up by now and only needs to be powered on. Simply press on the on button. Then go back to the I/O tab and press on the number 1 in the configuration output section.
7. Go back to where you were before and now you should be able to start the robot. You will hear a few cracking noises, don't worry as those are the brakes being disengaged.
8. You can now Connect to the MiR via the WiFi. (Network name: _MiR_S96_, Password: _mirex4you_)
   - The interface for contolling the MiR can be accessed through the website: http://192.168.12.20/ (Username: _Distributor_, Password: _distributor_)
   - Click the Play button. The light around the base turns Green. This means that the base is ready to recieve commands.
   - You can either use the [MiR Driver](https://github.com/DFKI-NI/mir_robot) to control the base or use the manual control option available next to the left of the battery icon to move the base around.
9. You can now manually move the end effector by using the Move tab!
10. (This step is only done once!) Now you need to connect your computer/laptop to the robot. Use the ethernet cable and connect it to your computer, then go to your network and click on the settings for the wired connection. Go to the IPv4 tab and click on Manual. This should allow you to add in the IP address to be used: type in 192.168.1.77 and if there is a field for subnet mask type in 255.255.255.0. Save this and now it is initialized so you don't have to do this every time
11. Go back to the tablet and switch to the installation tab and scroll down until you see external control in the list. Click on that and type in the following: for the IP address, type in 192.168.0.77, for the port, use 50002, for the host name, use the name you have for your computer (host name shouldn't matter).
12. In the UR monitor, go to "Installation" > "EtherNet/IP" and press "Disable". "PROFINET" can be disabled as well, but shouldn't make a difference.
13. Go to the program section and start a new empty program. Switch to Structure on the right and choose URCaps, then external control. There should now be a play button on the bottom left to start the program. Don't do that yet. The robot is now set up.
14. The command to launch and connect to both the robots are provided in the `real.launch` file. The IP address to connect to the robot must be mentioned in the launch file. Launch the launch file `real.launch`.

15. Press the play button in the lower left corner on the UR tablet. Or run control_robot` to start or stop the UR10. (Here: start)

    1. To start - `./control_robot play`
    2. To stop - `./control_robot stop`
    3. This uses a command line interface called Plink to send commands to the UR10. It can be installed from the following website: [PuTTY](https://www.chiark.greenend.org.uk/~sgtatham/putty/latest.html)
    4. The list of commands that can be used is taken from this article: [dashboard-server-e-series-port-29999](https://www.universal-robots.com/articles/ur/dashboard-server-e-series-port-29999/) with attached document [DashboardServer_e-Series_2022](https://s3-eu-west-1.amazonaws.com/ur-support-site/42728/DashboardServer_e-Series_2022.pdf).
    5. The keyword "easybot" is the password to get connected to the UR10.
    6. !!Caution!! While using velocity commands : The UR10 does not stop its movement if the velocity commands stop. Either the program running on the teach pendent should be paused/Stopped or another velocity command with values of `0` must be sent.
    7. The 2nd term in the `control_robot.sh` i.e `ocrtoc@phri-Inspiron-7577` is your `username`@`hostname`. `hostname` can be checked using the command `hostname` from the terminal. `username` can be checked using the command `whoami` from the terminal.

16. If the base stops due to Proximity alert or if the arm stops due to collision the I/O button 1 gets switched off. It needs to be toggled again to bring the arm to ready condition.

### Real Robot Experiments

1. Launch file `real.launch`
2. Run `rosrun dora control_robot.sh` to start or stop the UR10. (Here: start)
   1. To start - `rosrun dora control_robot.sh play`
   2. To stop - `rosrun dora control_robot.sh stop`
3. Run controller. One of these two opetions can be chosen.
   1. Run `roslaunch dora controller.launch` to stop the default loaded UR10 position controllers and load the desired velocity controller, for velocity control.
   2. Run `roslaunch dora real_moveit.launch` to use the moveit Motion planning interface to control the UR10 arm.
4. > :warning: There is an command in the launch file to control the MiR base using Teleop Keyboard. **BE EXTREMELY CAREFUL USING THIS. THE BASE IS FAST. COMMENT THIS FUNCTIONALITY IF ONLY ARM PLANNING IS REQUIRED.** > https://wiki.ros.org/stdr_simulator/Tutorials/Teleop%20with%20teleop_twist_keyboard

Example:

#### Terminal 1:

```bash
roslaunch dora real.launch
```

#### Terminal 2:

```bash
rosrun dora control_robot.sh play
```

#### Terminal 3:

```bash
roslaunch dora real_moveit.launch
```

#### Terminal 4:

For testing manipulator interface

```bash
python test_manipulator_interface.py
```
