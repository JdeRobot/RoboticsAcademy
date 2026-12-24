cmake_minimum_required(VERSION 3.10)
project(PackageDeliveryLibs CXX)

# Forzar el estándar C++17 para máxima compatibilidad con ROS 2 Lyrical
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)

set(ROS2_PACKAGES
    rclcpp
    nav_msgs
    geometry_msgs
    sensor_msgs
    std_msgs
    tf2
    tf2_geometry_msgs
    ros_gz_interfaces
    cv_bridge
    jderobot_drones_cpp
    as2_core
    as2_msgs
    as2_motion_reference_handlers
)

foreach(pkg IN LISTS ROS2_PACKAGES)
    find_package(${pkg} REQUIRED)
endforeach()

find_package(Boost REQUIRED COMPONENTS )
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED)

set(COMMON_INTERFACES_INCLUDE "/home/ws/install/common_interfaces_cpp/include")
set(DRONES_INCLUDE "/home/ws/install/jderobot_drones_cpp/include")
set(COMMON_INTERFACES_LIB "/home/ws/install/common_interfaces_cpp/lib/libcommon_interfaces_cpp.so")

# Dependencias por objetivo
set(WEBGUI_ROS_DEPS  rclcpp::rclcpp nav_msgs::nav_msgs tf2::tf2 tf2_geometry_msgs::tf2_geometry_msgs sensor_msgs::sensor_msgs std_msgs::std_msgs cv_bridge::cv_bridge)
set(WEBGUI_SYS_DEPS  Frequency  nlohmann_json::nlohmann_json)
set(HAL_ROS_DEPS     rclcpp::rclcpp geometry_msgs::geometry_msgs sensor_msgs::sensor_msgs std_msgs::std_msgs cv_bridge::cv_bridge ${jderobot_drones_cpp_LIBRARIES} as2_core::as2_core as2_msgs::as2_msgs as2_motion_reference_handlers::as2_motion_reference_handlers)


# --- libFrequency.so ---
add_library(Frequency SHARED src/Frequency.cpp)
target_include_directories(Frequency PUBLIC include)

# --- libWebGUI.so ---
add_library(WebGUI SHARED src/WebGUI.cpp)
target_include_directories(WebGUI PUBLIC include ${COMMON_INTERFACES_INCLUDE} ${OpenCV_INCLUDE_DIRS})

target_link_libraries(WebGUI ${WEBGUI_SYS_DEPS} ${WEBGUI_ROS_DEPS} ${COMMON_INTERFACES_LIB} ${OpenCV_LIBS})

# --- libHAL.so ---
add_library(HAL SHARED src/HAL.cpp)
target_include_directories(HAL PUBLIC include ${COMMON_INTERFACES_INCLUDE} ${DRONES_INCLUDE} ${OpenCV_INCLUDE_DIRS})

target_link_libraries(HAL ${OpenCV_LIBS} ${HAL_ROS_DEPS})