#!/usr/bin/env bash

echo "============================================================"
echo " GO2 + XT-16 timestamp check"
echo "============================================================"

echo ""
echo "[1] Local PC time:"
date -Ins

echo ""
echo "[2] Jetson time and synchronization status:"
ssh unitree@192.168.123.18 "date -Ins; date +%s; timedatectl | sed -n '1,12p'"

echo ""
echo "[3] /lidar_points header:"
timeout 3 ros2 topic echo /lidar_points --once --field header

echo ""
echo "[4] /imu header:"
timeout 3 ros2 topic echo /imu --once --field header

echo ""
echo "[5] Optional /utlidar/imu sample:"
timeout 3 ros2 topic echo /utlidar/imu --once || true

echo ""
echo "Expected:"
echo "  /lidar_points and /imu header.stamp should be close."
echo "  If /lidar_points is still years away from /imu, restart the XT-16 driver after fixing Jetson time."
