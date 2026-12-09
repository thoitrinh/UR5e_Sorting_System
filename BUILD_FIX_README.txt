UR5e workspace build fix (ROS 2 Jazzy / Gazebo Harmonic)

Why this patch exists
- cartesian_controller_simulation is a separate MuJoCo-backed simulation package.
- The UR5e conveyor project uses Gazebo Harmonic and does not need that package.
- cartesian_controller_tests previously required cartesian_controller_simulation
  unconditionally in CMake, so ignoring the MuJoCo package caused the test-only
  package to fail and interrupted the workspace build.

Changes
1. Adds COLCON_IGNORE to cartesian_controller_simulation.
2. Makes cartesian_controller_tests skip its integration test when the optional
   MuJoCo-backed package is unavailable. All runtime Cartesian controller
   packages remain in the build.

Install from the workspace root:
  unzip -o ~/Downloads/ur5e_build_fix_20261206.zip -d ~/ur5e_ws

Then build:
  cd ~/ur5e_ws
  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install

Do not delete build/install/log for this small source-only correction.
The MuJoCo-specific package and its integration tests are intentionally not
built; this does not remove the Cartesian controller packages used by the
workspace. A successful compile still needs a separate runtime launch test.
