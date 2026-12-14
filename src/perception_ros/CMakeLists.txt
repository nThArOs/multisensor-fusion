cmake_minimum_required(VERSION 3.22)
project(perception_ros LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(perception_msgs REQUIRED)
find_package(perception_core REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn)
find_package(rosbag2_cpp REQUIRED)

set(DEPS rclcpp rclcpp_components sensor_msgs nav_msgs geometry_msgs tf2 tf2_ros tf2_eigen
  tf2_msgs visualization_msgs message_filters perception_msgs std_msgs diagnostic_msgs)

# Tous les nœuds sont des composants : on peut les lancer séparément ou les composer
# dans un même process (communication intra-process, sans copie ni sérialisation).
add_library(perception_components SHARED
  src/conversions.cpp
  src/static_tf_cache.cpp
  src/lidar_detector_node.cpp
  src/thermal_detector_node.cpp
  src/radar_sim_node.cpp
  src/fusion_tracker_node.cpp
  src/calibration_node.cpp
  src/scenario_driver_node.cpp
  src/navigation_node.cpp
  src/attention_node.cpp
)
target_include_directories(perception_components PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(perception_components perception_core::perception_core ${OpenCV_LIBS})
ament_target_dependencies(perception_components ${DEPS})

rclcpp_components_register_node(perception_components
  PLUGIN "perception_ros::LidarDetectorNode" EXECUTABLE lidar_detector_node)
rclcpp_components_register_node(perception_components
  PLUGIN "perception_ros::ThermalDetectorNode" EXECUTABLE thermal_detector_node)
rclcpp_components_register_node(perception_components
  PLUGIN "perception_ros::RadarSimNode" EXECUTABLE radar_sim_node)
rclcpp_components_register_node(perception_components
  PLUGIN "perception_ros::FusionTrackerNode" EXECUTABLE fusion_tracker_node)
rclcpp_components_register_node(perception_components
  PLUGIN "perception_ros::CalibrationNode" EXECUTABLE calibration_node)
rclcpp_components_register_node(perception_components
  PLUGIN "perception_ros::ScenarioDriverNode" EXECUTABLE scenario_driver_node)

rclcpp_components_register_node(perception_components
  PLUGIN "perception_ros::NavigationNode" EXECUTABLE navigation_node)
rclcpp_components_register_node(perception_components
  PLUGIN "perception_ros::AttentionNode" EXECUTABLE attention_node)

# Rejeu déterministe d'un bag à travers les deux nœuds, sans DDS ni minuterie (banc d'évaluation).
add_executable(offline_replay src/offline_replay.cpp)
target_link_libraries(offline_replay perception_components)
ament_target_dependencies(offline_replay ${DEPS} rosbag2_cpp)
install(TARGETS offline_replay DESTINATION lib/${PROJECT_NAME})

install(TARGETS perception_components
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(perception_ros_tests test/nodes_test.cpp)
  target_link_libraries(perception_ros_tests perception_components)
  ament_target_dependencies(perception_ros_tests ${DEPS})
endif()

ament_package()
