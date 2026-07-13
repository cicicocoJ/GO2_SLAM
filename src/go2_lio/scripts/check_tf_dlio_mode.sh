#!/usr/bin/env bash
set -e

echo "============================================================"
echo " DLIO TF mode check"
echo "============================================================"

echo ""
echo "[1] TF publishers:"
ros2 topic info /tf -v || true
ros2 topic info /tf_static -v || true

echo ""
echo "[2] Expected DLIO transforms:"
echo "dlio_odom -> base_link:"
timeout 5 ros2 run tf2_ros tf2_echo dlio_odom base_link || true

echo ""
echo "base_link -> imu:"
timeout 5 ros2 run tf2_ros tf2_echo base_link imu || true

echo ""
echo "base_link -> hesai_lidar:"
timeout 5 ros2 run tf2_ros tf2_echo base_link hesai_lidar || true

echo ""
echo "[3] GO2 original TF should be absent or unused in DLIO mode:"
echo "odom -> base_footprint:"
timeout 3 ros2 run tf2_ros tf2_echo odom base_footprint || true

echo ""
echo "base_footprint -> base_link:"
timeout 3 ros2 run tf2_ros tf2_echo base_footprint base_link || true

echo ""
echo "============================================================"
echo "Expected in DLIO mode:"
echo "  OK: dlio_odom -> base_link"
echo "  OK: base_link -> imu"
echo "  OK: base_link -> hesai_lidar"
echo "  Avoid: odom -> base_footprint -> base_link"
echo "============================================================"
