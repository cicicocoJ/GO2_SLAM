#!/usr/bin/env bash
set -e

echo "============================================================"
echo " ROS2 duplicate node / publisher check"
echo "============================================================"

echo ""
echo "[1] All nodes with counts:"
ros2 node list -a | sort | uniq -c | sort -nr || true

echo ""
echo "[2] Possible duplicate nodes:"
ros2 node list -a | sort | uniq -c | awk '$1 > 1 {print}' || true

echo ""
echo "[3] /imu verbose info:"
ros2 topic info /imu -v || true

echo ""
echo "[4] /lidar_points verbose info:"
ros2 topic info /lidar_points -v || true

echo ""
echo "[5] DLIO node info:"
ros2 node info /dlio_odom_node || true
ros2 node info /dlio_map_node || true

echo ""
echo "[6] Topic rates:"
echo "/imu:"
timeout 6 ros2 topic hz /imu || true
echo ""
echo "/lidar_points:"
timeout 6 ros2 topic hz /lidar_points || true

echo ""
echo "============================================================"
echo "Expected:"
echo "1. /imu should normally have exactly one publisher."
echo "2. /lidar_points should normally have exactly one publisher."
echo "3. There should be only one /dlio_odom_node and one /dlio_map_node."
echo "4. If duplicate node names appear, stop all related launch processes and restart cleanly."
echo "============================================================"
