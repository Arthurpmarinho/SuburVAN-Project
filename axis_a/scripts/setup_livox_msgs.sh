#!/usr/bin/env bash
# Cree le paquet livox_ros_driver2 (messages seuls) dans un workspace ROS 2.
# Usage : bash setup_livox_msgs.sh [chemin_du_workspace]   (defaut : ~/ws_lidar)
set -e
WS=${1:-$HOME/ws_lidar}
D=$WS/src/livox_ros_driver2
mkdir -p $D/msg
rm -rf /tmp/livox_officiel
git clone --depth 1 https://github.com/Livox-SDK/livox_ros_driver2.git /tmp/livox_officiel
cp /tmp/livox_officiel/msg/CustomMsg.msg /tmp/livox_officiel/msg/CustomPoint.msg $D/msg/

cat > $D/package.xml << 'EOF'
<?xml version="1.0"?>
<package format="3">
  <name>livox_ros_driver2</name>
  <version>0.0.1</version>
  <description>Messages Livox uniquement</description>
  <maintainer email="philippe@example.com">philippe</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <depend>std_msgs</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
</package>
EOF

cat > $D/CMakeLists.txt << 'EOF'
cmake_minimum_required(VERSION 3.8)
project(livox_ros_driver2)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CustomPoint.msg"
  "msg/CustomMsg.msg"
  DEPENDENCIES std_msgs)
ament_package()
EOF

echo "OK : paquet cree dans $D"
