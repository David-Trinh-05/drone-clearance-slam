#!/usr/bin/env bash
# Build the ROS 2 Jazzy port without installing a hardware driver.
set -eo pipefail
workspace=${1:?supply a new colcon workspace directory}
source /opt/ros/jazzy/setup.bash
mkdir -p "$workspace/src"
cd "$workspace"
git clone https://github.com/Ericsii/FAST_LIO_ROS2.git src/fast_lio
git -C src/fast_lio checkout --detach 2fffc570a25d0df172720bac034fbdb6a13d2162
git -C src/fast_lio submodule update --init --recursive

# The upstream node also compiles a Livox subscriber. Use the upstream message
# definitions to satisfy that dependency while replaying standard PointCloud2.
interfaces=src/livox_ros_driver2
mkdir -p "$interfaces/msg"
for message in CustomPoint CustomMsg; do
    curl -fsSL "https://raw.githubusercontent.com/Livox-SDK/livox_ros_driver2/21445540f0d100dc86a7e6df312dd70bbdb4afdf/msg/$message.msg" -o "$interfaces/msg/$message.msg"
done
cat >"$interfaces/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.8)
project(livox_ros_driver2)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/CustomPoint.msg" "msg/CustomMsg.msg" DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE
cat >"$interfaces/package.xml" <<'XML'
<package format="3">
  <name>livox_ros_driver2</name>
  <version>0.0.1</version>
  <description>Livox ROS message interfaces for the FAST-LIO build.</description>
  <maintainer email="dev@livoxtech.com">Livox</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <depend>std_msgs</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export><build_type>ament_cmake</build_type></export>
</package>
XML
export CMAKE_BUILD_PARALLEL_LEVEL=1
colcon build --executor sequential --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
