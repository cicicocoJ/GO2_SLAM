#!/usr/bin/env bash
set -e

echo "============================================================"
echo " GO2 + XT16 + IMU LIO readiness check"
echo "============================================================"

echo ""
echo "[1] Required topics:"
ros2 topic list | grep -E "(/lidar_points|/imu|/lf/lowstate)" || true

echo ""
echo "[2] Topic types:"
ros2 topic info /lidar_points || true
ros2 topic info /imu || true

echo ""
echo "[3] Topic rates:"
echo "/lidar_points:"
timeout 6 ros2 topic hz /lidar_points || true
echo ""
echo "/imu:"
timeout 6 ros2 topic hz /imu || true

echo ""
echo "[4] Headers:"
echo "/lidar_points header:"
timeout 3 ros2 topic echo /lidar_points --once --field header || true
echo ""
echo "/imu header:"
timeout 3 ros2 topic echo /imu --once --field header || true

echo ""
echo "[5] TF checks:"
echo "base_link -> hesai_lidar:"
timeout 5 ros2 run tf2_ros tf2_echo base_link hesai_lidar || true

echo ""
echo "base_link -> imu:"
timeout 5 ros2 run tf2_ros tf2_echo base_link imu || true

echo ""
echo "============================================================"
echo "Expected before DLIO:"
echo "1. /lidar_points exists and is sensor_msgs/msg/PointCloud2"
echo "2. /imu exists and is sensor_msgs/msg/Imu"
echo "3. /lidar_points and /imu header.stamp are close"
echo "4. TF base_link -> hesai_lidar exists"
echo "5. TF base_link -> imu exists"
echo "============================================================"

echo ""
echo "Timestamp rule:"
echo "  /lidar_points follows Jetson system time."
echo "  /imu follows local PC system time."
echo "  Fix Jetson time first; do not compensate lidar timestamps with +28800 unless proven necessary."

echo ""
echo "DLIO input decision:"
echo "  pointcloud_topic: /lidar_points"
echo "  imu_topic:        /imu"
echo "  Do not use /lidar_points_synced unless a new timestamp issue appears."
