cmake_minimum_required(VERSION 3.22)
project(drone_inspection LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(perception_msgs REQUIRED)
find_package(perception_core REQUIRED)

add_library(drone_components SHARED
  src/ros_utils.cpp
  src/px4_bridge_node.cpp
  src/inspection_navigator_node.cpp
)
target_include_directories(drone_components PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(drone_components perception_core::perception_core)
ament_target_dependencies(drone_components rclcpp rclcpp_components geometry_msgs nav_msgs
  sensor_msgs std_msgs visualization_msgs tf2 tf2_ros tf2_eigen px4_msgs perception_msgs)

rclcpp_components_register_node(drone_components
  PLUGIN "drone_inspection::Px4BridgeNode" EXECUTABLE px4_bridge_node)
rclcpp_components_register_node(drone_components
  PLUGIN "drone_inspection::InspectionNavigatorNode" EXECUTABLE inspection_navigator_node)

install(TARGETS drone_components ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY models worlds config launch rviz DESTINATION share/${PROJECT_NAME})

ament_package()
