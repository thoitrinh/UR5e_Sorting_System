UR5e PICK / LIFT / SORT - SYNCHRONIZED PATCH (ROS 2 JAZZY)
Date: 2026-12-07

WHY THIS PATCH CHANGES MULTIPLE FILES
1) The active software-sync Xacro had gripper_tip_link at 0.1093262 m from tool0.
   The established TCP in the other 2F-85 variants is 0.172 m. The 62.7 mm
   discrepancy is large enough to move the commanded fingertip contact plane
   away from the workpiece. This patch restores 0.172 m in the ACTIVE Xacro.
2) The pick controller now inserts the exact 70 x 70 x 50 mm workpiece collision
   object into MoveIt BEFORE pre-pick/descent. This prevents planning the fingers
   through an invisible product.
3) Only the eight Robotiq finger/knuckle links are allowed to contact that
   product. The arm/wrist collision checks remain active. The product/belt pair
   and the known pedestal/base pair remain narrowly allowed for the lift.
4) Gazebo's DetachableJoint and MoveIt's AttachedCollisionObject both attach
   the product to wrist_3_link (the actual Gazebo link), not the MoveIt-only
   gripper_tip_link. This keeps the carried object transform consistent.
5) The three colored SDF models and base model are included and retained at
   70 x 70 x 50 mm; the MoveIt collision box uses the same dimensions.
6) Direct CMake/package dependencies for shape_msgs and runtime_link_attacher
   are declared instead of relying on transitive includes.

FILES CHANGED
- src/ur5e_pick_control/src/moveit_connection.cpp
- src/ur5e_pick_control/CMakeLists.txt
- src/ur5e_pick_control/package.xml
- src/ur_gripper_gz/urdf/ur_gripper_2f85_gz_software_sync.urdf.xacro
- src/ur5e_simulation/models/workpiece/model*.sdf (4 models)

UNCHANGED
- Conveyor manager, camera bridge, color detector, bin positions, world layout,
  launch topology, controller YAML and mimic synchronization logic.

APPLY
1) Stop the simulation with Ctrl+C.
2) Back up current files before extraction.
3) Extract this ZIP into ~/ur5e_ws.
4) Build:
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install --packages-up-to ur5e_pick_control ur_gripper_gz ur5e_simulation
5) source ~/ur5e_ws/install/setup.bash
6) ros2 launch ur5e_simulation simulation.launch.py

VALIDATION / LIMITATION
- Static checks: SDF/XML parse, Xacro XML parse, CMake/package dependency review,
  C++ structural checks, matching Gazebo/MoveIt workpiece dimensions.
- This container does not provide the user's ROS 2 Jazzy + Gazebo Harmonic runtime,
  so no claim of successful runtime grasp/lift/sort is made. First runtime proof is
  that the fingers straddle the sides, close without passing through the box, and
  the box follows wrist_3_link during the initial lift.
