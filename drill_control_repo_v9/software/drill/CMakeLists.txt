cmake_minimum_required(VERSION 3.8)
project(drill_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ambition_interfaces REQUIRED)

include_directories(include)

add_executable(drill_driver_node src/drill_driver_node.cpp)
ament_target_dependencies(drill_driver_node
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  diagnostic_msgs
  ambition_interfaces
)

add_executable(drill_teleop_node src/drill_teleop_node.cpp)
ament_target_dependencies(drill_teleop_node
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  sensor_msgs
  ambition_interfaces
)

install(TARGETS
  drill_driver_node
  drill_teleop_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  include
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
