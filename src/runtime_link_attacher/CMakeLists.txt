cmake_minimum_required(VERSION 3.8)
project(runtime_link_attacher)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(gz-sim8 QUIET)
if(gz-sim8_FOUND)
  set(GZ_SIM_TARGET gz-sim8::gz-sim8)
else()
  find_package(gz-sim7 QUIET)
  if(gz-sim7_FOUND)
    set(GZ_SIM_TARGET gz-sim7::gz-sim7)
  else()
    message(FATAL_ERROR "Could not find gz-sim7 or gz-sim8. Install Gazebo Harmonic (or compatible) development packages.")
  endif()
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/AttachLink.srv"
  "srv/DetachLink.srv"
)

set(PLUGIN_TARGET ${PROJECT_NAME}_plugin)

add_library(${PLUGIN_TARGET} SHARED
  src/runtime_link_attacher.cpp
)

set_target_properties(${PLUGIN_TARGET}
  PROPERTIES OUTPUT_NAME ${PROJECT_NAME}
)

target_include_directories(${PLUGIN_TARGET}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PLUGIN_TARGET}
  rclcpp
)

target_link_libraries(${PLUGIN_TARGET}
  ${GZ_SIM_TARGET}
)

add_dependencies(${PLUGIN_TARGET}
  ${PROJECT_NAME}__rosidl_generator_cpp
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(${PLUGIN_TARGET} ${cpp_typesupport_target})

install(TARGETS ${PLUGIN_TARGET}
  LIBRARY DESTINATION lib
)

install(DIRECTORY include/
  DESTINATION include
)

# Export the generated C++ service headers as part of this package.
# This makes <runtime_link_attacher/srv/attach_link.hpp> available to
# downstream packages such as ur5e_pick_control after sourcing install/setup.bash.
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp/
  DESTINATION include
)

install(DIRECTORY srv/
  DESTINATION share/${PROJECT_NAME}/srv
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime)

ament_package()
