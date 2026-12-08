cmake_minimum_required(VERSION 3.10)
project(slam_cpp)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration search kdtree features)

set(livox_typesupport livox_ros_driver2::livox_ros_driver2__rosidl_typesupport_cpp)

add_executable(lecteur_bag src/lecteur_bag.cpp)
target_include_directories(lecteur_bag PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(lecteur_bag PRIVATE
  rclcpp::rclcpp
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  ${livox_typesupport}
  ${PCL_LIBRARIES})

install(TARGETS lecteur_bag DESTINATION lib/${PROJECT_NAME})
add_executable(scans src/scans.cpp)
target_include_directories(scans PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(scans PRIVATE
  rclcpp::rclcpp
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  ${livox_typesupport}
  ${PCL_LIBRARIES})
install(TARGETS scans DESTINATION lib/${PROJECT_NAME})
add_executable(odometrie src/odometrie.cpp)
target_include_directories(odometrie PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(odometrie PRIVATE
  rclcpp::rclcpp
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  ${livox_typesupport}
  ${PCL_LIBRARIES})
install(TARGETS odometrie DESTINATION lib/${PROJECT_NAME})

find_package(small_gicp REQUIRED)
add_executable(odometrie_rapide src/odometrie_rapide.cpp)
target_link_libraries(odometrie_rapide PRIVATE
  rclcpp::rclcpp
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  ${livox_typesupport}
  small_gicp::small_gicp)
install(TARGETS odometrie_rapide DESTINATION lib/${PROJECT_NAME})

add_executable(exporter_carte src/exporter_carte.cpp)
install(TARGETS exporter_carte DESTINATION lib/${PROJECT_NAME})

add_executable(diagnostic_bags src/diagnostic_bags.cpp)
target_link_libraries(diagnostic_bags PRIVATE
  rclcpp::rclcpp
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  ${livox_typesupport})
install(TARGETS diagnostic_bags DESTINATION lib/${PROJECT_NAME})

ament_package()
