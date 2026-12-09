cmake_minimum_required(VERSION 3.8)
project(ur5e_pick_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(runtime_link_attacher REQUIRED)

add_executable(moveit_connection src/moveit_connection.cpp)

ament_target_dependencies(moveit_connection
  rclcpp
  rclcpp_action
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  std_msgs
  control_msgs
  shape_msgs
  runtime_link_attacher
)

install(TARGETS moveit_connection DESTINATION lib/${PROJECT_NAME})

ament_package()
