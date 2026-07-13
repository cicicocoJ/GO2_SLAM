#!/usr/bin/env bash
set -e

PROJECT_ROOT="/home/ceci/unitree-go2-slam-toolbox-main"

source "${PROJECT_ROOT}/scripts/env_go2_cyclone.sh"

echo "Stopping ROS2 daemon to avoid stale Fast DDS discovery state..."
ros2 daemon stop || true

echo "============================================================"
echo " Launching GO2 + XT16 + IMU DLIO input stack"
echo " DLIO itself is NOT started yet."
echo " Default XT-16 yaw is already calibrated to +90 deg."
echo " Extra launch arguments can still be passed for testing."
echo "============================================================"

ros2 launch go2_lio go2_xt16_dlio.launch.py \
  start_lidar:=true \
  start_dlio:=false \
  "$@"
