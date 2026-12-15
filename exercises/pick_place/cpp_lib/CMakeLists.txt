cmake_minimum_required(VERSION 3.10)
project(PickPlaceLibs CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)

set(ROS2_PACKAGES
    rclcpp
    rclcpp_action
    ros2srrc_data
    control_msgs
    trajectory_msgs
    builtin_interfaces
    linkattacher_msgs
    std_msgs
    cv_bridge
)

foreach(pkg IN LISTS ROS2_PACKAGES)
    find_package(${pkg} REQUIRED)
endforeach()

find_package(Boost REQUIRED COMPONENTS)
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED)

set(COMMON_INTERFACES_INCLUDE "/home/ws/install/common_interfaces_cpp/include")
set(COMMON_INTERFACES_LIB "/home/ws/install/common_interfaces_cpp/lib/libcommon_interfaces_cpp.so")

set(WEBGUI_ROS_DEPS  rclcpp::rclcpp std_msgs::std_msgs cv_bridge::cv_bridge)
set(WEBGUI_SYS_DEPS  Frequency nlohmann_json::nlohmann_json)
set(HAL_ROS_DEPS     rclcpp::rclcpp rclcpp_action::rclcpp_action ros2srrc_data::ros2srrc_data control_msgs::control_msgs trajectory_msgs::trajectory_msgs builtin_interfaces::builtin_interfaces std_msgs::std_msgs)


# --- libFrequency.so ---
add_library(Frequency SHARED src/Frequency.cpp)
target_include_directories(Frequency PUBLIC include)

# --- libWebGUI.so ---
add_library(WebGUI SHARED src/WebGUI.cpp)
target_include_directories(WebGUI PUBLIC include ${COMMON_INTERFACES_INCLUDE} ${OpenCV_INCLUDE_DIRS})
# ament_target_dependencies(WebGUI ${WEBGUI_ROS_DEPS})
target_link_libraries(WebGUI ${WEBGUI_SYS_DEPS} ${COMMON_INTERFACES_LIB} ${OpenCV_LIBS} ${WEBGUI_ROS_DEPS})

# --- libHAL.so ---
# One library with the HAL of every arm and gripper, each one in its own header
add_library(HAL SHARED
    src/hal_common.cpp
    src/HAL.cpp
    src/HAL_dobot.cpp
    src/HAL_rg2.cpp
    src/HAL_sgb40.cpp
)
target_include_directories(HAL PUBLIC include)
# ament_target_dependencies(HAL ${HAL_ROS_DEPS})
target_link_libraries(HAL ${HAL_ROS_DEPS})
