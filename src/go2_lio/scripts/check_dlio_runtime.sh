#!/usr/bin/env bash
set -e

echo "============================================================"
echo " DLIO runtime diagnosis"
echo "============================================================"

echo ""
echo "[0] Duplicate node check:"
ros2 node list -a | sort | uniq -c | sort -nr || true

echo ""
echo "[0.1] /imu verbose publisher check:"
ros2 topic info /imu -v || true

echo ""
echo "[1] DLIO nodes:"
ros2 node list | grep -i dlio || true

echo ""
echo "[2] /dlio_odom_node info:"
timeout 5 ros2 node info /dlio_odom_node || true

echo ""
echo "[3] /dlio_map_node info:"
timeout 5 ros2 node info /dlio_map_node || true

echo ""
echo "[4] Dump /dlio_odom_node parameters:"
if timeout 5 ros2 param dump /dlio_odom_node > /tmp/dlio_odom_params.yaml; then
  echo "Saved: /tmp/dlio_odom_params.yaml"
else
  echo "Failed to dump /dlio_odom_node parameters."
  rm -f /tmp/dlio_odom_params.yaml
fi

echo ""
echo "[5] Dump /dlio_map_node parameters:"
if timeout 5 ros2 param dump /dlio_map_node > /tmp/dlio_map_params.yaml; then
  echo "Saved: /tmp/dlio_map_params.yaml"
else
  echo "Failed to dump /dlio_map_node parameters."
  rm -f /tmp/dlio_map_params.yaml
fi

echo ""
echo "[6] Relevant topics:"
ros2 topic list | grep -E "dlio|odom|path|map|cloud|imu|lidar" || true

echo ""
echo "[7] Topic rates:"
echo "/imu:"
timeout 8 ros2 topic hz /imu || true
echo ""
echo "/lidar_points:"
timeout 8 ros2 topic hz /lidar_points || true

echo ""
echo "[8] Topic headers:"
echo "/imu header:"
timeout 3 ros2 topic echo /imu --once --field header || true
echo ""
echo "/lidar_points header:"
timeout 3 ros2 topic echo /lidar_points --once --field header || true

echo ""
echo "============================================================"
echo "Diagnosis hints:"
echo "  DLIO should subscribe to /lidar_points and /imu."
echo "  If DLIO IMU rate is far from ros2 topic hz /imu, check remapping and parameter files."
echo "  If robot is static but Distance Traveled grows quickly, check IMU axis, LiDAR-IMU extrinsic, and timestamp synchronization."
echo "============================================================"

echo ""
echo "Duplicate startup warning:"
echo "  Do not run input stack twice."
echo "  If scripts/launch_go2_xt16_dlio_inputs.sh is already running,"
echo "  start DLIO with:"
echo "    ros2 launch go2_lio go2_xt16_dlio_run.launch.py start_inputs:=false"
