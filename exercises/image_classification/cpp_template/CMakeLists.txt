cmake_minimum_required(VERSION 3.8)
project(academy)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(common_interfaces_cpp REQUIRED)

find_package(nlohmann_json REQUIRED)
find_package(Boost REQUIRED COMPONENTS  thread)

set(dependencies
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  message_filters
  tf2_ros
  tf2_geometry_msgs
  common_interfaces_cpp
)

find_path(ONNXRUNTIME_INCLUDE_DIR NAMES onnxruntime_cxx_api.h)
find_library(ONNXRUNTIME_LIB NAMES onnxruntime)

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/libs/include
)
if(ONNXRUNTIME_INCLUDE_DIR)
  include_directories(${ONNXRUNTIME_INCLUDE_DIR})
endif()

link_directories(${CMAKE_CURRENT_SOURCE_DIR}/libs)

add_library(${PROJECT_NAME} SHARED academy.cpp)
target_link_libraries(${PROJECT_NAME}
  nlohmann_json::nlohmann_json
  rclcpp::rclcpp
  sensor_msgs::sensor_msgs
  nav_msgs::nav_msgs
  geometry_msgs::geometry_msgs
  std_msgs::std_msgs
  message_filters::message_filters
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  common_interfaces_cpp::common_interfaces_cpp
)
if(ONNXRUNTIME_LIB)
  target_link_libraries(${PROJECT_NAME} ${ONNXRUNTIME_LIB})
endif()

add_executable(academyCode main.cpp)
target_link_libraries(academyCode
  ${PROJECT_NAME}
  WebGUI
  Frequency
  nlohmann_json::nlohmann_json
  
  Boost::thread
  rclcpp::rclcpp
  sensor_msgs::sensor_msgs
  nav_msgs::nav_msgs
  geometry_msgs::geometry_msgs
  std_msgs::std_msgs
  message_filters::message_filters
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  common_interfaces_cpp::common_interfaces_cpp
)
if(ONNXRUNTIME_LIB)
  target_link_libraries(academyCode ${ONNXRUNTIME_LIB})
endif()

install(TARGETS
  academyCode
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()