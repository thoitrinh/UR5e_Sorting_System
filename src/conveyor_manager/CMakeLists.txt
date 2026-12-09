cmake_minimum_required(VERSION 3.16)
project(conveyor_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(PkgConfig REQUIRED)

pkg_check_modules(GZ REQUIRED IMPORTED_TARGET
  gz-transport13
  gz-msgs10
)

add_executable(conveyor_manager_node
  src/conveyor_manager.cpp
)

ament_target_dependencies(conveyor_manager_node
  rclcpp
  ament_index_cpp
  std_msgs
)

target_link_libraries(conveyor_manager_node
  PkgConfig::GZ
)

install(TARGETS
  conveyor_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
