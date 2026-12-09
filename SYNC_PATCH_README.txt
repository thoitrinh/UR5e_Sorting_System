UR5e + Robotiq 2F-85 synchronization patch
==========================================

Apply this patch from the root of ~/ur5e_ws. It contains only changed source files.

Main changes
------------
1. simulation.launch.py now starts the complete pipeline:
   Gazebo/UR5e/Robotiq + one MoveIt launch + camera bridge + color detector +
   Planning Scene + pick/place controller + conveyor manager.
   The pick controller and conveyor manager start only after static Planning
   Scene setup exits successfully.
2. Planning Scene geometry is aligned to the actual world SDF and includes
   the collision geometry of the camera gantry. The active scene setup creates
   23 static objects. The old ur5e_scene_setup.py is NOT launched.
3. moveit_connection.cpp adds each detected workpiece to MoveIt's scene after
   the gripper closes, attaches it to gripper_tip_link during transport, then
   detaches it after release. The temporary MoveIt object is removed after
   release; Gazebo retains the physical product in the bin.
4. Conveyor Manager waits 600 ms after stopping Zone 2 before publishing the
   pick command, allowing the belt to decelerate and updating the product pose.
5. Package dependencies were updated. Gripper comments now describe the
   software mimic controller rather than obsolete fixed-joint test wording.

Apply
-----
cd ~/ur5e_ws
unzip -o ~/Downloads/ur5e_sync_patch.zip -d ~/ur5e_ws

Build
-----
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to ur5e_simulation
source install/setup.bash

If rosdep reports missing dependencies, run:
rosdep install --from-paths src --ignore-src -r -y

Launch the complete simulation with ONE command:
ros2 launch ur5e_simulation simulation.launch.py

Do NOT launch ur_2f85_gz_control.launch.py or ur_moveit.launch.py separately;
they are already included by simulation.launch.py. This avoids duplicate
Gazebo/robot/MoveIt instances.

Important safety / validation notes
-----------------------------------
- This launch explicitly sets execute_motion:=true for the pick controller.
  The robot will move automatically when a workpiece reaches the pick station.
  Use this launch only with the Gazebo simulation, not a physical robot.
- Python syntax, XML, and YAML static checks passed while preparing this patch.
- This environment does not contain ROS 2, colcon, or the MoveIt headers, so
  the C++ package could not be compiled here. A successful local colcon build
  is still required before running the simulation.
- If the build fails, do not launch. Send the complete first compiler error
  and the package name that failed.
- After launch, check:
    ros2 control list_controllers
    ros2 action list | grep gripper_controller
    ros2 topic echo /conveyor/state
    ros2 node list
  There should be one MoveIt bringup launched by the nested UR5e+gripper
  bringup, one ur5e_moveit_connection, one conveyor_manager, and one
  color_detection_node.
