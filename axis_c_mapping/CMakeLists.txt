cmake_minimum_required(VERSION 3.10)
project(axis_c_mapping LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration search kdtree features)
find_package(small_gicp REQUIRED)

set(livox_typesupport livox_ros_driver2::livox_ros_driver2__rosidl_typesupport_cpp)

# Libraries every program that reads a ROS 2 bag needs.
set(bag_libraries
  rclcpp::rclcpp
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  ${livox_typesupport})

# --- odometry: estimate the trajectory from the bags ---
add_executable(gicp_odometry src/odometry/gicp_odometry.cpp)
target_link_libraries(gicp_odometry PRIVATE ${bag_libraries} small_gicp::small_gicp)

add_executable(pcl_odometry src/odometry/pcl_odometry.cpp)
target_include_directories(pcl_odometry PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(pcl_odometry PRIVATE ${bag_libraries} ${PCL_LIBRARIES})

# --- map: turn a raw map into the deliverable map (standard library only) ---
add_executable(export_map src/map/export_map.cpp)

# --- tools: read and check the recordings ---
add_executable(read_bag src/tools/read_bag.cpp)
target_include_directories(read_bag PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(read_bag PRIVATE ${bag_libraries} ${PCL_LIBRARIES})

add_executable(extract_scans src/tools/extract_scans.cpp)
target_include_directories(extract_scans PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(extract_scans PRIVATE ${bag_libraries} ${PCL_LIBRARIES})

add_executable(diagnose_bags src/tools/diagnose_bags.cpp)
target_link_libraries(diagnose_bags PRIVATE ${bag_libraries})

install(TARGETS
  gicp_odometry pcl_odometry export_map read_bag extract_scans diagnose_bags
  DESTINATION lib/${PROJECT_NAME})

ament_package()
