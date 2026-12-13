#!/bin/bash
# Checks that everything romi_control.launch.py needs is installed.
# Works inside the Docker container and on a native ROS 2 Humble install.

GREEN='\033[0;32m'; RED='\033[0;31m'; YELLOW='\033[1;33m'; NC='\033[0m'
FAIL=0

if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo -e "${RED}❌ ROS 2 Humble not found in /opt/ros/humble${NC}"; exit 1
fi
source /opt/ros/humble/setup.bash

echo "1. ROS 2 packages"
PKGS=$(ros2 pkg list 2>/dev/null)
for p in ros_gz_sim ros_gz_bridge robot_state_publisher joint_state_publisher \
         robot_localization slam_toolbox nav2_map_server tf2_ros rviz2 sensor_msgs_py; do
    if grep -qx "$p" <<< "$PKGS"; then
        echo -e "   ${GREEN}✅ $p${NC}"
    else
        echo -e "   ${RED}❌ $p   →  sudo apt install ros-humble-${p//_/-}${NC}"; FAIL=1
    fi
done

echo "2. Gazebo Fortress"
if command -v ign > /dev/null 2>&1; then
    echo -e "   ${GREEN}✅ $(ign gazebo --version 2>&1 | head -1)${NC}"
else
    echo -e "   ${RED}❌ ign not found  →  sudo apt install ignition-fortress${NC}"; FAIL=1
fi

echo "3. Python modules"
for m in numpy cv2; do
    if python3 -c "import $m" 2>/dev/null; then
        echo -e "   ${GREEN}✅ $m${NC}"
    else
        echo -e "   ${RED}❌ $m${NC}"; FAIL=1
    fi
done

echo "4. Romi workspace"
WS="${ROMI_WS:-$(cd "$(dirname "$0")/../romi_ws" 2>/dev/null && pwd)}"
if [ -f "$WS/install/romi_gazebo/lib/libromi_encoder_plugin.so" ]; then
    echo -e "   ${GREEN}✅ built: $WS${NC}"
else
    echo -e "   ${YELLOW}⚠️  not built yet: cd $WS && colcon build${NC}"
fi

echo "5. Environment"
echo "   ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset, 0>}   GZ_VERSION=${GZ_VERSION:-<unset>}"

if [ $FAIL -eq 0 ]; then
    echo -e "${GREEN}All required components found.${NC}"
else
    echo -e "${RED}Some components are missing (see above).${NC}"
fi
exit $FAIL
