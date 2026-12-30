# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)
project(fastlio2npu VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
option(FASTLIO_K3_FRONT "Use the K3 SpeRT A100 scheduler" ON)
option(FASTLIO_PARALLEL_MATCH "Parallel CPU matching and fallback via OpenMP" ON)
option(FASTLIO_WITH_LIVOX "Read Livox CustomMsg in addition to PointCloud2" OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(Threads REQUIRED)

# Do not discover SpeRT or compile the RISC-V-only runtime in CPU builds.
if(FASTLIO_K3_FRONT)
  add_subdirectory(runtime)
endif()

add_library(fastlio2npu_core STATIC
  src/commons.cpp
  src/ros_input.cpp
  include/ikd-Tree/ikd_Tree.cpp
  src/lio_builder/imu_processor.cpp
  src/lio_builder/lio_builder.cpp)
target_include_directories(fastlio2npu_core PUBLIC include ${PCL_INCLUDE_DIRS})
target_compile_definitions(fastlio2npu_core PUBLIC ${PCL_DEFINITIONS})
ament_target_dependencies(fastlio2npu_core rclcpp sensor_msgs nav_msgs geometry_msgs pcl_conversions)
# The filter uses omp_get_wtime even with a serial matching loop.
target_link_libraries(fastlio2npu_core ${PCL_LIBRARIES} Eigen3::Eigen OpenMP::OpenMP_CXX Threads::Threads)
if(FASTLIO_K3_FRONT)
  target_compile_definitions(fastlio2npu_core PUBLIC FASTLIO_K3_FRONT=1)
  target_link_libraries(fastlio2npu_core k3_pool)
endif()
if(FASTLIO_PARALLEL_MATCH)
  set_property(SOURCE src/lio_builder/lio_builder.cpp APPEND PROPERTY COMPILE_DEFINITIONS FASTLIO_PARALLEL_MATCH)
endif()
if(FASTLIO_WITH_LIVOX)
  find_package(livox_ros_driver2 REQUIRED)
  target_compile_definitions(fastlio2npu_core PUBLIC FASTLIO_HAS_LIVOX=1)
  ament_target_dependencies(fastlio2npu_core livox_ros_driver2)
endif()

add_executable(odometry_node src/odometry_node.cpp)
ament_target_dependencies(odometry_node rclcpp tf2_ros)
target_link_libraries(odometry_node fastlio2npu_core)
if(FASTLIO_K3_FRONT)
  # Use the scheduler shipped beside this node even without a shell library path.
  set_target_properties(odometry_node PROPERTIES INSTALL_RPATH "$ORIGIN/..")
endif()
install(TARGETS odometry_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

if(BUILD_TESTING)
  enable_testing()
  if(FASTLIO_K3_FRONT)
    add_executable(fast_tree_test tests/fast_tree_test.cpp)
    target_link_libraries(fast_tree_test fastlio2npu_core)
    target_compile_options(fast_tree_test PRIVATE -UNDEBUG)
    add_test(NAME fast_tree_test COMMAND fast_tree_test)
  endif()
  foreach(name IN ITEMS input_pipeline_test zupt_test gravity_initializer_test)
    add_executable(${name} tests/${name}.cpp)
    if(name STREQUAL "input_pipeline_test")
      target_link_libraries(${name} fastlio2npu_core)
    else()
      target_include_directories(${name} PRIVATE include)
      target_link_libraries(${name} Eigen3::Eigen)
    endif()
    target_compile_options(${name} PRIVATE -UNDEBUG)
    add_test(NAME ${name} COMMAND ${name})
  endforeach()
endif()

ament_package()
