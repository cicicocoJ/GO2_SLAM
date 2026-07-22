#!/usr/bin/env bash

source /opt/ros/humble/setup.bash
source /home/ceci/unitree_ros2/cyclonedds_ws/install/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Bag replay / offline tuning mode:
# do not bind CycloneDDS to GO2 wired interface.
unset CYCLONEDDS_URI

# Keep all ROS2 communication on this laptop.
export ROS_LOCALHOST_ONLY=1

source /home/ceci/unitree-go2-slam-toolbox-main/install/setup.bash

echo "============================================================"
echo " GO2 XT16 DLIO local bag replay environment loaded"
echo " RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo " ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
echo " CYCLONEDDS_URI=$CYCLONEDDS_URI"
echo " Workspace: /home/ceci/unitree-go2-slam-toolbox-main"
echo "============================================================"
