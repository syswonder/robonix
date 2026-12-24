#!/usr/bin/env bash
# Build only the message and service definitions of the vendor ROS 2 SDK
# package (slamware_ros_sdk) into rbnx-build/vendor_ws. The vendor SDK is not
# part of this repository: point SLAMWARE_ROS2_SDK at the SDK you obtained
# from the vendor, either the .tar.gz or an unpacked directory.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
SDK="${SLAMWARE_ROS2_SDK:?set SLAMWARE_ROS2_SDK to the vendor ROS 2 SDK archive or directory}"
WS="$PKG/rbnx-build/vendor_ws"
DEST="$WS/src/slamware_ros_sdk"
rm -rf "$WS"
mkdir -p "$DEST" "$WS/unpack"

if [[ -f "$SDK" ]]; then
    tar -xzf "$SDK" -C "$WS/unpack" --wildcards '*slamware_ros_sdk/msg/*' '*slamware_ros_sdk/srv/*'
    SRC="$(dirname "$(find "$WS/unpack" -type d -path '*slamware_ros_sdk/msg' | head -n 1)")"
else
    SRC="$(dirname "$(find "$SDK" -type d -path '*slamware_ros_sdk/msg' | head -n 1)")"
fi
[[ -d "$SRC/msg" && -d "$SRC/srv" ]] || { echo "no slamware_ros_sdk msg/srv under $SDK" >&2; exit 1; }
cp -r "$SRC/msg" "$SRC/srv" "$DEST/"
rm -rf "$WS/unpack"

cat > "$DEST/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>slamware_ros_sdk</name>
  <version>0.0.0</version>
  <description>Interface definitions of the vendor ROS 2 SDK node, generated at build time.</description>
  <maintainer email="maintainers@example.invalid">slamware-chassis maintainers</maintainer>
  <license>BSD</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <depend>geometry_msgs</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export><build_type>ament_cmake</build_type></export>
</package>
XML
cat > "$DEST/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.8)
project(slamware_ros_sdk)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
file(GLOB MSGS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} msg/*.msg)
file(GLOB SRVS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} srv/*.srv)
rosidl_generate_interfaces(${PROJECT_NAME} ${MSGS} ${SRVS} DEPENDENCIES geometry_msgs)
ament_package()
CMAKE

cd "$WS"
colcon build --base-paths src --build-base build --install-base install \
    --event-handlers console_direct- >/dev/null
echo "[build] vendor interfaces built in $WS/install"
