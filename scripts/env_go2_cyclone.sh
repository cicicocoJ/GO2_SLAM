#!/usr/bin/env bash

# GO2 + Unitree ROS2 CycloneDDS environment.
# This script must be sourced, not executed:
#   source scripts/env_go2_cyclone.sh

source /opt/ros/humble/setup.bash
source /home/ceci/unitree_ros2/cyclonedds_ws/install/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
<NetworkInterface name="enx00e04c36178d" priority="default" multicast="default"/>
</Interfaces></General></Domain></CycloneDDS>'

source /home/ceci/unitree-go2-slam-toolbox-main/install/setup.bash

echo "============================================================"
echo " GO2 CycloneDDS environment loaded"
echo " RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"
echo " CYCLONEDDS_URI=${CYCLONEDDS_URI}"
echo " Workspace: /home/ceci/unitree-go2-slam-toolbox-main"
echo "============================================================"
