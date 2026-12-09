UR5e pick-height correction

Change: set pick_tcp_offset default from +0.035 m to 0.0 m.
Reason: the command z from Conveyor Manager is the workpiece center (z=0.4875 m),
and MoveIt targets gripper_tip_link, which the Xacro defines at the fingertip center.
The previous +35 mm placed the fingertip-center target 10 mm above the top face of a
50 mm high workpiece, so the fingers approached too high to surround its sides.

This patch only corrects the pick TCP height. It does NOT prove physical grasping or
change Gazebo contact/friction. Verify gripper action and joint motion separately.

Apply from ~/ur5e_ws:
  unzip -o ~/Downloads/ur5e_pick_height_fix.zip -d ~/ur5e_ws
  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install --packages-select ur5e_pick_control
  source install/setup.bash

Then restart the full launch. Test one product and inspect the gripper fingers before
letting the conveyor feed more products.
