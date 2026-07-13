#!/usr/bin/env bash
set -e

echo "============================================================"
echo " GO2 frame alignment check"
echo "============================================================"

echo ""
echo "Expected default XT-16 yaw in GO2 DLIO mode:"
echo "  base_link -> hesai_lidar yaw: +1.5708 rad (+90 deg)"
echo "  base_link x-axis should point to GO2 physical front."
echo "  base_link y-axis should point to GO2 physical left."

echo ""
echo "[1] TF base_link -> hesai_lidar:"
timeout 5 ros2 run tf2_ros tf2_echo base_link hesai_lidar || true

echo ""
echo "[2] TF base_link -> imu:"
timeout 5 ros2 run tf2_ros tf2_echo base_link imu || true

echo ""
echo "[3] TF dlio_odom -> base_link:"
timeout 5 ros2 run tf2_ros tf2_echo dlio_odom base_link || true

echo ""
echo "[4] Current DLIO odometry:"
timeout 3 ros2 topic echo /dlio/odom_node/odom --once || true

echo ""
echo "Manual RViz check:"
echo "  Fixed Frame: dlio_odom"
echo "  Add TF Axes and RobotModel"
echo "  The red x-axis of base_link should point to the GO2 head/front."
echo "  The green y-axis should point to the GO2 left side."
echo "  The blue z-axis should point upward."
echo ""
echo "Test yaw candidates:"
echo "  default:   xt16_yaw:=1.5708"
echo "  yaw0 test: xt16_yaw:=0.0"
echo "  minus90:   xt16_yaw:=-1.5708"
echo "============================================================"
