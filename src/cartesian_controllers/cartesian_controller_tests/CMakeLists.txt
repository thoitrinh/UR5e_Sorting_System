cmake_minimum_required(VERSION 3.10)
project(cartesian_controller_tests)

find_package(ament_cmake REQUIRED)

# These are optional integration tests for the standalone Cartesian simulation
# stack. The UR5e conveyor project uses Gazebo Harmonic, not MuJoCo.
if(BUILD_TESTING)
  find_package(cartesian_controller_base QUIET)
  find_package(cartesian_motion_controller QUIET)
  find_package(cartesian_force_controller QUIET)
  find_package(cartesian_compliance_controller QUIET)
  find_package(cartesian_controller_handles QUIET)
  find_package(cartesian_controller_simulation QUIET)
  find_package(controller_manager_msgs QUIET)
  find_package(launch_testing_ament_cmake QUIET)

  if(cartesian_controller_base_FOUND AND
     cartesian_motion_controller_FOUND AND
     cartesian_force_controller_FOUND AND
     cartesian_compliance_controller_FOUND AND
     cartesian_controller_handles_FOUND AND
     cartesian_controller_simulation_FOUND AND
     controller_manager_msgs_FOUND AND
     launch_testing_ament_cmake_FOUND)
    add_launch_test(integration_tests/integration_tests.py TIMEOUT 180)
  else()
    message(STATUS
      "Skipping Cartesian integration tests: optional Cartesian simulation "
      "test dependencies are unavailable. The UR5e Gazebo runtime packages "
      "are built independently of these tests.")
  endif()
endif()

ament_package()
