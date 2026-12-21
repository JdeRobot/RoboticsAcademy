cmake_minimum_required(VERSION 3.10)
project(TomatoesHarvestingLibs CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)

set(ROS2_PACKAGES
    rclcpp
    rclcpp_action
    ros2srrc_data
    control_msgs
    trajectory_msgs
    builtin_interfaces
    geometry_msgs
    nav_msgs
    sensor_msgs
    std_msgs
    cv_bridge
)

foreach(pkg IN LISTS ROS2_PACKAGES)
    find_package(${pkg} REQUIRED)
endforeach()

find_package(Boost REQUIRED COMPONENTS )
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

set(COMMON_INTERFACES_INCLUDE "/home/ws/install/common_interfaces_cpp/include")
set(COMMON_INTERFACES_LIB "/home/ws/install/common_interfaces_cpp/lib/libcommon_interfaces_cpp.so")

set(WEBGUI_ROS_DEPS  rclcpp::rclcpp std_msgs::std_msgs sensor_msgs::sensor_msgs cv_bridge::cv_bridge)
set(WEBGUI_SYS_DEPS  Frequency  nlohmann_json::nlohmann_json ${OpenCV_LIBS})
set(HAL_ROS_DEPS     rclcpp::rclcpp rclcpp_action::rclcpp_action ros2srrc_data::ros2srrc_data control_msgs::control_msgs trajectory_msgs::trajectory_msgs builtin_interfaces::builtin_interfaces geometry_msgs::geometry_msgs nav_msgs::nav_msgs sensor_msgs::sensor_msgs std_msgs::std_msgs cv_bridge::cv_bridge)


# --- libFrequency.so ---
add_library(Frequency SHARED src/Frequency.cpp)
target_include_directories(Frequency PUBLIC include)

# --- libWebGUI.so ---
add_library(WebGUI SHARED src/WebGUI.cpp)
target_include_directories(WebGUI PUBLIC include ${COMMON_INTERFACES_INCLUDE} ${OpenCV_INCLUDE_DIRS})

target_link_libraries(WebGUI ${WEBGUI_SYS_DEPS} ${WEBGUI_ROS_DEPS} ${COMMON_INTERFACES_LIB})

# --- libHAL.so ---
add_library(HAL SHARED src/HAL.cpp)
target_include_directories(HAL PUBLIC include ${COMMON_INTERFACES_INCLUDE} ${OpenCV_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})

target_link_libraries(HAL ${COMMON_INTERFACES_LIB} ${OpenCV_LIBS} ${HAL_ROS_DEPS})
