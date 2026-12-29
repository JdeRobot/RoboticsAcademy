cmake_minimum_required(VERSION 4.2.3)
project(academy)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ros2srrc_data REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(linkattacher_msgs REQUIRED)
find_package(common_interfaces_cpp REQUIRED)

find_package(nlohmann_json REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)

set(dependencies
  rclcpp
  rclcpp_action
  ros2srrc_data
  sensor_msgs
  std_msgs
  geometry_msgs
  trajectory_msgs
  control_msgs
  builtin_interfaces
  moveit_msgs
  linkattacher_msgs
  common_interfaces_cpp
)

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/libs/include
)

link_directories(${CMAKE_CURRENT_SOURCE_DIR}/libs)

add_library(${PROJECT_NAME} SHARED academy.cpp)
target_link_libraries(${PROJECT_NAME}
  nlohmann_json::nlohmann_json
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ros2srrc_data::ros2srrc_data
  sensor_msgs::sensor_msgs
  std_msgs::std_msgs
  geometry_msgs::geometry_msgs
  trajectory_msgs::trajectory_msgs
  control_msgs::control_msgs
  builtin_interfaces::builtin_interfaces
  moveit_msgs::moveit_msgs
  linkattacher_msgs::linkattacher_msgs
  common_interfaces_cpp::common_interfaces_cpp
)

add_executable(academyCode main.cpp)
target_link_libraries(academyCode
  ${PROJECT_NAME}
  HAL
  WebGUI
  Frequency
  nlohmann_json::nlohmann_json
  Boost::thread
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ros2srrc_data::ros2srrc_data
  sensor_msgs::sensor_msgs
  std_msgs::std_msgs
  geometry_msgs::geometry_msgs
  trajectory_msgs::trajectory_msgs
  control_msgs::control_msgs
  builtin_interfaces::builtin_interfaces
  moveit_msgs::moveit_msgs
  linkattacher_msgs::linkattacher_msgs
  common_interfaces_cpp::common_interfaces_cpp
)

install(TARGETS
  academyCode
  ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()
