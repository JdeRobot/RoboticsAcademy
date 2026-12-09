cmake_minimum_required(VERSION 3.10)
project(PalletizingLibs CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)

set(ROS2_PACKAGES
    rclcpp
    rclcpp_action
    ros2srrc_data
    std_msgs
    sensor_msgs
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
set(HAL_ROS_DEPS     rclcpp::rclcpp rclcpp_action::rclcpp_action ros2srrc_data::ros2srrc_data std_msgs::std_msgs sensor_msgs::sensor_msgs)


# --- libFrequency.so ---
add_library(Frequency SHARED src/Frequency.cpp)
target_include_directories(Frequency PUBLIC include)

# --- libWebGUI.so ---
add_library(WebGUI SHARED src/WebGUI.cpp)
target_include_directories(WebGUI PUBLIC include ${COMMON_INTERFACES_INCLUDE} ${OpenCV_INCLUDE_DIRS})
# ament_target_dependencies(WebGUI ${WEBGUI_ROS_DEPS})
target_link_libraries(WebGUI ${WEBGUI_SYS_DEPS} ${COMMON_INTERFACES_LIB} ${OpenCV_LIBS} ${WEBGUI_ROS_DEPS})

# --- libHAL.so ---
add_library(HAL SHARED src/HAL.cpp)
target_include_directories(HAL PUBLIC include)
# ament_target_dependencies(HAL ${HAL_ROS_DEPS})
target_link_libraries(HAL nlohmann_json::nlohmann_json ${HAL_ROS_DEPS})
