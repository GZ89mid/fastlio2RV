# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)
project(fastlio2rv VERSION 0.2.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
option(FASTLIO_PARALLEL_MATCH "Parallel point processing via OpenMP" ON)
option(FASTLIO_TUNE_K3 "Tune Eigen filter code generation for the K3 GCC toolchain" OFF)
option(FASTLIO_WITH_LIVOX "Read Livox CustomMsg in addition to PointCloud2" OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(Threads REQUIRED)

# Use the compiler's default target ISA. CPU kernels use Eigen and OpenMP
# without architecture-specific headers, -march overrides or vendor plugins.
add_library(fastlio2rv_tree STATIC include/ikd-Tree/ikd_Tree.cpp)
target_include_directories(fastlio2rv_tree PUBLIC include ${PCL_INCLUDE_DIRS})
target_compile_definitions(fastlio2rv_tree PUBLIC ${PCL_DEFINITIONS})
target_link_libraries(fastlio2rv_tree PUBLIC Eigen3::Eigen Threads::Threads)

add_library(fastlio2rv_core STATIC
  src/commons.cpp
  src/ros_input.cpp
  src/lio_builder/imu_processor.cpp
  src/lio_builder/lio_builder.cpp)
target_include_directories(fastlio2rv_core PUBLIC include ${PCL_INCLUDE_DIRS})
target_compile_definitions(fastlio2rv_core PUBLIC ${PCL_DEFINITIONS})
ament_target_dependencies(fastlio2rv_core rclcpp rcl_interfaces sensor_msgs nav_msgs geometry_msgs pcl_conversions)
# The filter uses omp_get_wtime even with a serial matching loop.
target_link_libraries(fastlio2rv_core fastlio2rv_tree ${PCL_LIBRARIES} Eigen3::Eigen OpenMP::OpenMP_CXX Threads::Threads)
if(FASTLIO_PARALLEL_MATCH)
  set_property(SOURCE src/lio_builder/lio_builder.cpp src/lio_builder/imu_processor.cpp APPEND PROPERTY COMPILE_DEFINITIONS FASTLIO_PARALLEL_MATCH)
endif()
if(FASTLIO_TUNE_K3 AND CMAKE_SYSTEM_PROCESSOR MATCHES "^riscv64" AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  # On K3 GCC 15, auto-vectorizing the filter's small Eigen products can
  # exceed the 100 ms scan budget. Leave the ISA and other sources alone.
  set_property(SOURCE src/lio_builder/lio_builder.cpp APPEND PROPERTY COMPILE_OPTIONS -fno-tree-vectorize)
endif()
if(FASTLIO_WITH_LIVOX)
  find_package(livox_ros_driver2 REQUIRED)
  target_compile_definitions(fastlio2rv_core PUBLIC FASTLIO_HAS_LIVOX=1)
  ament_target_dependencies(fastlio2rv_core livox_ros_driver2)
endif()

add_executable(odometry_node src/odometry_node.cpp)
ament_target_dependencies(odometry_node rclcpp tf2_ros)
target_link_libraries(odometry_node fastlio2rv_core)
install(TARGETS odometry_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

if(BUILD_TESTING)
  enable_testing()
  foreach(name IN ITEMS input_pipeline_test fast_tree_test zupt_test gravity_initializer_test)
    add_executable(${name} tests/${name}.cpp)
    if(name STREQUAL "fast_tree_test")
      target_link_libraries(${name} fastlio2rv_tree)
    elseif(name STREQUAL "input_pipeline_test")
      target_link_libraries(${name} fastlio2rv_core)
    else()
      target_include_directories(${name} PRIVATE include)
      target_link_libraries(${name} Eigen3::Eigen)
    endif()
    target_compile_options(${name} PRIVATE -UNDEBUG)
    add_test(NAME ${name} COMMAND ${name})
  endforeach()
endif()

ament_package()
