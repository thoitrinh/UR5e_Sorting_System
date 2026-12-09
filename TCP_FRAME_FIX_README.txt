UR5e + Robotiq 2F-85 TCP frame correction

File replaced:
src/ur_python_utilities/ur_gripper_gz/urdf/ur_gripper_2f85_gz_software_sync.urdf.xacro

Reason:
The previous gripper_tip_joint origin was 0.172 m from tool0. The Xacro joint chain
places the midpoint of the left/right fingertip joint frames at approximately:
0.011 + 0.05490452 - 0.00376347 + 0.04718515 = 0.1093262 m from tool0.
The old TCP therefore sat about 62.7 mm beyond the fingertip-frame midpoint.
MoveIt targets gripper_tip_link, so it could report the TCP at the pick pose while
the actual fingers remained too high. This patch moves the TCP frame back to the
fingertip-frame midpoint; with pick_tcp_offset=0.0, the arm should descend farther
for the same workpiece-center target.

Apply from ~/ur5e_ws:
unzip -o ~/Downloads/ur5e_tcp_frame_fix.zip -d ~/ur5e_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ur_gripper_gz
source install/setup.bash

Stop the old simulation completely before relaunching. Verify the actual fingertip
position visually before enabling a full pick/place cycle. This corrects the MoveIt
TCP frame only; it does not by itself solve Gazebo grasp physics or attach/detach.
