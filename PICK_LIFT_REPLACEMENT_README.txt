UR5e / Robotiq 2F-85 — grasp and lift replacement

This patch changes only the grasp/lift integration and the TCP calibration
required by that sequence. Conveyor, camera, color detection, bins, and the
overall launch architecture are retained.

Files changed:
  src/ur5e_pick_control/src/moveit_connection.cpp
  src/ur5e_pick_control/CMakeLists.txt
  src/ur5e_pick_control/package.xml
  src/ur_gripper_gz/urdf/ur_gripper_2f85_gz_software_sync.urdf.xacro
  src/ur5e_simulation/launch/simulation.launch.py
  src/ur5e_simulation/worlds/two_conveyor_test.sdf (comment consistency)
  src/ur_gripper_gz/scripts/gripper_mimic_sync.py (executable bit)

Grasp sequence:
  1. Open gripper and move to pre-pick.
  2. Descend with the calibrated fingertip-center TCP.
  3. Add the actual 70x70x50 mm product to MoveIt.
  4. Create the Gazebo detachable fixed joint while the gripper is open,
     using wrist_3_link (a real Gazebo link), before finger contact.
  5. Attach the MoveIt collision object to gripper_tip_link.
  6. Close the fingers and plan the initial clearance lift.
  7. Continue to the safe transit height and color bin.
  8. Detach in Gazebo, open the gripper, and clear the MoveIt object.

Why the order matters:
  - The DART DetachableJoint plugin is already included in the world.
  - It is created before the fingers close, avoiding creation while the
    robot and workpiece are already in contact.
  - The Gazebo parent is wrist_3_link, not the fixed gripper_tip_link frame.
  - The MoveIt object dimensions match the active colored workpiece SDFs.
  - gripper_tip_link is restored to the original 0.172 m fingertip-center
    reference, and pick_tcp_offset is set to zero to avoid double-offset.

Apply from the workspace root (~/ur5e_ws):
  unzip -o ur5e_pick_lift_replacement.zip -d ~/ur5e_ws
  source /opt/ros/jazzy/setup.bash
  cd ~/ur5e_ws
  colcon build --symlink-install --packages-up-to ur5e_pick_control ur_gripper_gz ur5e_simulation
  source install/setup.bash
  ros2 launch ur5e_simulation simulation.launch.py

Do not delete the whole build/ or install/ directories. The build command rebuilds the pick controller, gripper description package,
and simulation launch package together with their declared dependencies.

Validation note:
  This patch was statically reviewed against the archived source and SDFs.
  It has not been executed in Gazebo in this environment; runtime grasp and
  lift must still be confirmed on the user's ROS 2 Jazzy machine.
