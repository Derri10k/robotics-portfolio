cmake_minimum_required(VERSION 3.16)
project(rmcl_controllers LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
set(DEPS
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  trajectory_msgs
  control_msgs
)
foreach(dep IN ITEMS ${DEPS})
  find_package(${dep} REQUIRED)
endforeach()

# The controller plugin (a shared library that ros2_control loads at runtime)
add_library(pid_effort_controller SHARED src/pid_effort_controller.cpp)
target_include_directories(pid_effort_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(pid_effort_controller ${DEPS})
pluginlib_export_plugin_description_file(controller_interface rmcl_controllers.xml)

install(TARGETS pid_effort_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Pure C++ tests: the PID maths and trajectory sampling, no ROS needed to run them
  ament_add_gtest(test_pid test/test_pid.cpp)
  target_include_directories(test_pid PRIVATE include)
  ament_add_gtest(test_trajectory_sampler test/test_trajectory_sampler.cpp)
  target_include_directories(test_trajectory_sampler PRIVATE include)
endif()

ament_export_include_directories(include)
ament_export_libraries(pid_effort_controller)
ament_export_dependencies(${DEPS})
ament_package()
