#!/usr/bin/env bash
set -e

echo "============================================================"
echo " GO2 + XT16 + IMU + DLIO input check"
echo "============================================================"

echo ""
echo "[1] ROS topics:"
ros2 topic list | grep -E "(/lidar_points|/imu|/lf/lowstate)" || true

echo ""
echo "[2] /lidar_points type:"
ros2 topic info /lidar_points || true

echo ""
echo "[3] /imu type:"
ros2 topic info /imu || true

echo ""
echo "[4] /lidar_points hz, press Ctrl+C after several seconds if needed:"
timeout 6 ros2 topic hz /lidar_points || true

echo ""
echo "[5] /imu hz, press Ctrl+C after several seconds if needed:"
timeout 6 ros2 topic hz /imu || true

echo ""
echo "[6] One /lidar_points message header:"
timeout 3 ros2 topic echo /lidar_points --once --field header || true

echo ""
echo "[7] One /imu message:"
timeout 3 ros2 topic echo /imu --once || true

echo ""
echo "[8] TF check:"
timeout 5 ros2 run tf2_ros tf2_echo base_link hesai_lidar || true

echo ""
echo "[9] If /lidar_points is unknown, XT-16 driver is not running."
echo "    Start with:"
echo "    ros2 launch go2_lio go2_xt16_dlio.launch.py start_lidar:=true start_dlio:=false"
