cmake_minimum_required(VERSION 3.16)
project(odometry LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# One library for the core of Axis B. It does not depend on ROS (see docs/design/axis_b_uml.md).
add_library(odometry
  src/datatypes/motion.cpp
  src/datatypes/pose.cpp
  src/filtering/crop_range.cpp
  src/filtering/scan_filter.cpp
  src/filtering/segment_ground.cpp
  src/filtering/voxel_downsample.cpp
  src/input/kitti_reader.cpp
  src/local_map/local_map.cpp
)
target_include_directories(odometry PUBLIC include)
target_link_libraries(odometry PUBLIC Eigen3::Eigen)
target_compile_options(odometry PRIVATE -Wall -Wextra -Wpedantic)

# Tests
include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(odometry_tests
    tests/datatypes/test_motion.cpp
    tests/datatypes/test_pose.cpp
    tests/datatypes/test_imu_sample.cpp
    tests/datatypes/test_scan.cpp
    tests/datatypes/test_registration_result.cpp
    tests/datatypes/test_keyframe.cpp
    tests/datatypes/test_status_enums.cpp
    tests/datatypes/test_scan_result.cpp
    tests/datatypes/test_neighbor_search.cpp
    tests/filtering/test_crop_range.cpp
    tests/filtering/test_voxel_downsample.cpp
    tests/filtering/test_scan_filter.cpp
    tests/filtering/test_segment_ground.cpp
    tests/filtering/test_filtering_edge_cases.cpp
    tests/input/test_kitti_reader.cpp
    tests/local_map/test_local_map.cpp
  )
  target_link_libraries(odometry_tests PRIVATE odometry GTest::gtest GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(odometry_tests)
endif()
