cmake_minimum_required(VERSION 3.22)
project(perception_core VERSION 0.1.0 LANGUAGES CXX)

# Bibliothèque C++17 sans dépendance ROS : testable et réutilisable sur cible embarquée.
set(PERCEPTION_WITH_CUDA "AUTO" CACHE STRING "Kernels CUDA : AUTO (si nvcc est trouvé), ON ou OFF")
set_property(CACHE PERCEPTION_WITH_CUDA PROPERTY STRINGS AUTO ON OFF)
option(BUILD_TESTING "Compiler les tests unitaires" ON)
option(PERCEPTION_BUILD_DEMO "Compiler la démo de fusion hors ROS" ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# --- Détection de CUDA ---------------------------------------------------------
set(_use_cuda OFF)
if(PERCEPTION_WITH_CUDA STREQUAL "AUTO" OR PERCEPTION_WITH_CUDA)
  include(CheckLanguage)
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    set(_use_cuda ON)
  elseif(PERCEPTION_WITH_CUDA AND NOT PERCEPTION_WITH_CUDA STREQUAL "AUTO")
    message(FATAL_ERROR "PERCEPTION_WITH_CUDA=ON mais aucun compilateur CUDA trouvé")
  endif()
endif()

set(CORE_SOURCES
  src/sync/pose_buffer.cpp
  src/sync/imu_integrator.cpp
  src/sync/ego_motion.cpp
  src/calibration/pinhole_camera.cpp
  src/calibration/rigid_registration.cpp
  src/calibration/extrinsic_calibrator.cpp
  src/calibration/time_offset.cpp
  src/lidar/preprocessor.cpp
  src/lidar/cpu_preprocessor.cpp
  src/lidar/ground_segmenter.cpp
  src/lidar/euclidean_clusterer.cpp
  src/lidar/lidar_detector.cpp
  src/lidar/free_space_map.cpp
  src/lidar/sweep_motion.cpp
  src/thermal/threshold_backend.cpp
  src/thermal/hotspot_detector.cpp
  src/radar/radar_model.cpp
  src/radar/radar_simulator.cpp
  src/tracking/motion_model.cpp
  src/tracking/measurement_model.cpp
  src/tracking/assignment.cpp
  src/tracking/track_lifecycle.cpp
  src/tracking/multi_target_tracker.cpp
  src/navigation/obstacle_avoider.cpp
  src/navigation/attention.cpp
  src/mapping/voxel_map.cpp
  src/planning/local_planner.cpp
  src/planning/mission.cpp
  src/inspection/anomaly_mapper.cpp
)

if(_use_cuda)
  enable_language(CUDA)
  find_package(CUDAToolkit REQUIRED)
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    # Turing, Ampere, Ada, Jetson Orin (87)
    set(CMAKE_CUDA_ARCHITECTURES 75 86 87 89)
  endif()
  set(CMAKE_CUDA_STANDARD 17)
  list(APPEND CORE_SOURCES
    src/gpu/cuda/device.cu
    src/gpu/cuda/cuda_preprocessor.cu
    src/gpu/cuda/cuda_threshold.cu)
  message(STATUS "perception_core : backend CUDA activé (${CMAKE_CUDA_COMPILER_VERSION})")
else()
  list(APPEND CORE_SOURCES src/gpu/stub/gpu_stub.cpp)
  message(STATUS "perception_core : CPU uniquement")
endif()

add_library(perception_core ${CORE_SOURCES})
add_library(perception_core::perception_core ALIAS perception_core)
target_include_directories(perception_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(perception_core PUBLIC Eigen3::Eigen)
target_compile_options(perception_core PRIVATE
  $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra -Wpedantic>
  $<$<COMPILE_LANGUAGE:CUDA>:--expt-relaxed-constexpr -Xcompiler=-Wall>)
if(_use_cuda)
  target_link_libraries(perception_core PRIVATE CUDA::cudart)
  target_compile_definitions(perception_core PUBLIC PERCEPTION_HAS_CUDA=1)
endif()

# --- Démo hors ROS ------------------------------------------------------------
if(PERCEPTION_BUILD_DEMO)
  add_executable(fusion_demo tools/fusion_demo.cpp)
  target_include_directories(fusion_demo PRIVATE tools)
  target_link_libraries(fusion_demo PRIVATE perception_core)
  add_executable(inspection_sim tools/inspection_sim.cpp)
  target_include_directories(inspection_sim PRIVATE tools)
  target_link_libraries(inspection_sim PRIVATE perception_core)
  add_executable(bench_preprocess tools/bench_preprocess.cpp)
  target_link_libraries(bench_preprocess PRIVATE perception_core)
  install(TARGETS fusion_demo bench_preprocess inspection_sim RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()

# --- Tests ----------------------------------------------------------------------
if(BUILD_TESTING)
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(perception_core_tests
    test/sync_test.cpp
    test/calibration_test.cpp
    test/lidar_test.cpp
    test/thermal_test.cpp
    test/radar_test.cpp
    test/tracking_test.cpp
    test/scenario_test.cpp
    test/navigation_test.cpp
    test/frames_test.cpp
    test/mapping_test.cpp
    test/planning_test.cpp
    test/inspection_test.cpp
    test/inspection_flight_test.cpp
  )
  target_include_directories(perception_core_tests PRIVATE tools)
  target_link_libraries(perception_core_tests PRIVATE perception_core GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(perception_core_tests)
endif()

# --- Installation (find_package(perception_core) depuis les paquets ROS 2) -----
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
install(TARGETS perception_core EXPORT perception_coreTargets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT perception_coreTargets NAMESPACE perception_core::
  DESTINATION share/${PROJECT_NAME}/cmake)
configure_package_config_file(cmake/perception_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/perception_coreConfig.cmake
  INSTALL_DESTINATION share/${PROJECT_NAME}/cmake)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/perception_coreConfigVersion.cmake
  COMPATIBILITY SameMajorVersion)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/perception_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/perception_coreConfigVersion.cmake
  DESTINATION share/${PROJECT_NAME}/cmake)
install(FILES package.xml DESTINATION share/${PROJECT_NAME})
