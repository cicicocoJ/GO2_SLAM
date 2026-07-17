# Jetson rosbag 录制与笔记本 DLIO 回放流程

本文档覆盖：

```text
Jetson 开机校时
→ Jetson 一键启动录包输入节点
→ 键盘控制 GO2
→ 录制 rosbag
→ 将 bag 复制到笔记本
→ 验证后删除 Jetson bag
→ 笔记本离线运行 DLIO
→ 回放 bag
→ 查看和保存地图
→ 清理相关进程
```

## Jetson 录制前准备

固定环境：

```text
Jetson 用户：unitree
Jetson IP：192.168.123.18
Jetson 系统：Ubuntu 20.04
Jetson ROS2：Foxy
Jetson 工程目录：/home/unitree/unitree-go2-slam-toolbox-main
Jetson GO2 工作空间：/home/unitree/go2_bridge_ws
Jetson Hesai 工作空间：/home/unitree/hesai_ws
Jetson Hesai 启动脚本：/home/unitree/go2_bridge_ws/scripts/start_hesai_lidar.sh
Jetson bag 保存目录：/home/unitree/unitree-go2-slam-toolbox-main/bags/field_tests

笔记本用户：ceci
笔记本系统：Ubuntu 22.04
笔记本 ROS2：Humble
笔记本工程目录：/home/ceci/unitree-go2-slam-toolbox-main
笔记本 bag 目录：/home/ceci/unitree-go2-slam-toolbox-main/bags/field_tests
笔记本离线回放环境脚本：/home/ceci/unitree-go2-slam-toolbox-main/scripts/env_go2_dlio_replay_local.sh
```

已确认节点命令：

```text
lowstate_to_imu:
  package: go2_driver
  executable: lowstate_to_imu
  command: ros2 run go2_driver lowstate_to_imu

twist_bridge:
  package: go2_twist_bridge
  executable: twist_bridge
  command: ros2 run go2_twist_bridge twist_bridge
```

Jetson 录制给笔记本离线 DLIO 使用的最小 bag 只需要：

```text
/lidar_points
/imu
/tf_static
```

Jetson 录包时不需要启动：

```text
DLIO
dlio_map_node
map_filter
RViz
slam_toolbox
robot_localization
pointcloud_to_laserscan
```

## Jetson ROS2 环境要求：统一使用 CycloneDDS

Jetson 录制链路必须使用：

```text
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

每个 Jetson 终端在执行任何 `ros2` 命令前，都先运行：

```bash
cd /home/unitree/unitree-go2-slam-toolbox-main
source scripts/env_jetson_bag_record.sh
```

该脚本默认使用 CycloneDDS，并在 `CYCLONEDDS_URI` 未设置时选择 Jetson 有线接口 `eth0`，与 Hesai 启动脚本保持一致；如果外部已经提供有效 `CYCLONEDDS_URI`，脚本不会覆盖。

不要在 source 环境前执行：

```bash
ros2 daemon start
```

如果 daemon 已经在 Fast DDS 环境中启动，先停止/杀掉它，然后在 CycloneDDS 环境中运行第一个 `ros2` 命令，让 daemon 自动重启：

```bash
cd /home/unitree/unitree-go2-slam-toolbox-main
source scripts/env_jetson_bag_record.sh

ros2 daemon stop || true
pkill -TERM -f '/opt/ros/foxy/bin/_ros2_daemon' || true

ros2 node list
pgrep -af _ros2_daemon
```

`pgrep` 输出中应包含：

```text
--rmw-implementation rmw_cyclonedds_cpp
```

如果看到 `rmw_fastrtps_cpp`，说明该终端或 daemon 环境错误，应重新 stop/kill daemon 后再 source 环境。

## 每次 Jetson 开机后的第一步

Jetson 无 RTC 模块，断电重启后可能回到 1970 年。每次 Jetson 断电重启后，必须先运行下面两个校时脚本中的一个。

校时完成前不要启动 Hesai、IMU、录包或 DLIO；运行过程中不要再次突然修改系统时间。

### 方式 A：Jetson 没有互联网，通过笔记本有线校时

SSH 有线校时的目标是：

```text
确保 Jetson 时间有效；
避免 1970 年时间戳；
避免录制过程中突然跳变系统时间。
```

当前 Jetson 录包模式下，LiDAR 与 IMU 都在 Jetson 上打时间戳。只要 Jetson 自身时间有效且录制过程中不跳变，0.1～0.3 秒的笔记本—Jetson 偏差不影响后续笔记本离线 DLIO。

如果需要小于 50 ms 的跨机器同步，不要依赖 SSH `date` 校时，应使用 NTP、Chrony 或 PTP。

在笔记本运行：

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main

bash scripts/jetson_time/sync_jetson_time_from_laptop.sh
```

可选覆盖：

```bash
JETSON_HOST=192.168.123.18 \
MAX_TIME_DIFF_SEC=0.30 \
bash scripts/jetson_time/sync_jetson_time_from_laptop.sh
```

### 方式 B：Jetson 已经联网，通过 NTP 校时

在笔记本运行：

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main

bash scripts/jetson_time/sync_jetson_time_from_ntp.sh
```

### 部署脚本和 ROS2 包到 Jetson

在笔记本执行：

```bash
rsync -avh --info=progress2 \
  /home/ceci/unitree-go2-slam-toolbox-main/scripts/jetson_time/ \
  unitree@192.168.123.18:/home/unitree/unitree-go2-slam-toolbox-main/scripts/jetson_time/
```

同步清理脚本：

```bash
rsync -avh --info=progress2 \
  /home/ceci/unitree-go2-slam-toolbox-main/scripts/jetson_bag_inputs/ \
  unitree@192.168.123.18:/home/unitree/unitree-go2-slam-toolbox-main/scripts/jetson_bag_inputs/
```

同步 Jetson 录包环境脚本：

```bash
rsync -avh --info=progress2 \
  /home/ceci/unitree-go2-slam-toolbox-main/scripts/env_jetson_bag_record.sh \
  unitree@192.168.123.18:/home/unitree/unitree-go2-slam-toolbox-main/scripts/env_jetson_bag_record.sh

ssh unitree@192.168.123.18 \
  'chmod +x /home/unitree/unitree-go2-slam-toolbox-main/scripts/env_jetson_bag_record.sh /home/unitree/unitree-go2-slam-toolbox-main/scripts/jetson_bag_inputs/*.sh'
```

同步 `go2_driver`：

```bash
rsync -avh --info=progress2 \
  /home/ceci/unitree-go2-slam-toolbox-main/src/base/go2_driver/ \
  unitree@192.168.123.18:/home/unitree/unitree-go2-slam-toolbox-main/src/base/go2_driver/
```

同步 `go2_twist_bridge`：

```bash
rsync -avh --info=progress2 \
  /home/ceci/unitree-go2-slam-toolbox-main/src/base/go2_twist_bridge/ \
  unitree@192.168.123.18:/home/unitree/unitree-go2-slam-toolbox-main/src/base/go2_twist_bridge/
```

在 Jetson 编译：

```bash
ssh unitree@192.168.123.18

cd /home/unitree/unitree-go2-slam-toolbox-main
source scripts/env_jetson_bag_record.sh

colcon build \
  --packages-select \
  go2_driver \
  go2_twist_bridge \
  --symlink-install \
  --executor sequential
```

## Jetson 节点启动

### Jetson 终端 1：一键启动录包输入节点

登录：

```bash
ssh unitree@192.168.123.18
```

加载环境：

```bash
cd /home/unitree/unitree-go2-slam-toolbox-main
source scripts/env_jetson_bag_record.sh
```

启动：

```bash
ros2 launch go2_driver go2_xt16_bag_inputs.launch.py
```

该 launch 已完成：

```text
时间检查
pkill 清理
启动 Hesai
启动 lowstate_to_imu
启动 twist_bridge
发布 base_link -> hesai_lidar 静态 TF
```

可选参数：

```bash
ros2 launch go2_driver go2_xt16_bag_inputs.launch.py \
  require_time_sync:=true \
  cleanup_first:=true \
  start_lidar:=true \
  start_imu:=true \
  start_twist_bridge:=true \
  publish_lidar_tf:=true
```

### Jetson 终端 2：验证输入节点

```bash
cd /home/unitree/unitree-go2-slam-toolbox-main
source scripts/env_jetson_bag_record.sh

ros2 topic info /lidar_points --verbose
ros2 topic hz /lidar_points

ros2 topic info /imu --verbose
ros2 topic hz /imu

ros2 topic info /tf_static --verbose

ros2 topic info /cmd_vel --verbose
ros2 topic info /api/sport/request --verbose
```

## 键盘控制与录包

### Jetson 终端 3：启动键盘控制

键盘控制仍然单独运行，不由一键 launch 自动启动。

```bash
cd /home/unitree/unitree-go2-slam-toolbox-main
source scripts/env_jetson_bag_record.sh

ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args \
  -p speed:=0.10 \
  -p turn:=0.15
```

常用按键：

```text
i：前进
,：后退
j：左转
l：右转
k：停止
```

开始录制后先静止 20～30 秒。

### Jetson 终端 4：录制 bag

rosbag 仍然单独运行，不由一键 launch 自动开始。

```bash
cd /home/unitree/unitree-go2-slam-toolbox-main
source scripts/env_jetson_bag_record.sh

mkdir -p bags/field_tests

TEST_NAME="01_forward_backward"

BAG_PATH="bags/field_tests/${TEST_NAME}_raw_$(date +%Y%m%d_%H%M%S)"

ros2 bag record \
  -o "${BAG_PATH}" \
  /lidar_points \
  /imu \
  /tf_static
```

按一次 `Ctrl+C` 正常结束录制。

结束后检查：

```bash
ros2 bag info "${BAG_PATH}"
```

必须确认三个话题都有消息：

```text
/lidar_points
/imu
/tf_static
```

### 推荐动作测试顺序

```text
00_static：
静止 30～60 秒

01_forward_backward：
静止 20 秒
前进约 1 米
停止 5 秒
后退约 1 米
静止 10 秒

02_small_turn：
静止 20 秒
慢速转 30°～45°
停止 5 秒
转回
静止 10 秒

03_uturn_fail：
最后才录制慢速掉头场景
```

## 复制与删除 bag

### 笔记本终端 1：复制 bag 到笔记本

在笔记本执行：

```bash
mkdir -p /home/ceci/unitree-go2-slam-toolbox-main/bags/field_tests

rsync -avh --info=progress2 \
  unitree@192.168.123.18:/home/unitree/unitree-go2-slam-toolbox-main/bags/field_tests/ \
  /home/ceci/unitree-go2-slam-toolbox-main/bags/field_tests/
```

检查最新 bag：

```bash
ls -1dt /home/ceci/unitree-go2-slam-toolbox-main/bags/field_tests/*/
```

设置最新 bag：

```bash
BAG="$(ls -1dt /home/ceci/unitree-go2-slam-toolbox-main/bags/field_tests/*/ | head -1)"
echo "${BAG}"
ros2 bag info "${BAG}"
```

### 笔记本终端 1：验证后删除 Jetson bag

只有在笔记本上执行 `ros2 bag info` 成功后，才能删除 Jetson 副本。

先明确要删除的 bag 目录名：

```bash
BAG_NAME="实际bag目录名"
```

删除 Jetson 上这一份 bag：

```bash
ssh unitree@192.168.123.18 \
"rm -rf -- '/home/unitree/unitree-go2-slam-toolbox-main/bags/field_tests/${BAG_NAME}'"
```

检查 Jetson 剩余空间：

```bash
ssh unitree@192.168.123.18 \
'ls -lh /home/unitree/unitree-go2-slam-toolbox-main/bags/field_tests && df -h /home/unitree'
```

不要使用自动删除所有 bag 的命令。

## 笔记本离线回放

### 笔记本终端 1：回放前清理

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_dlio_replay_local.sh

pkill -f rviz2 || true
pkill -f dlio_odom_node || true
pkill -f dlio_map_node || true
pkill -f dlio_map_filter_node || true
pkill -f go2_xt16_dlio || true
pkill -f "ros2 bag play" || true

ros2 daemon stop
ros2 daemon start
```

检查离线环境：

```bash
echo "ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
echo "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo "CYCLONEDDS_URI=$CYCLONEDDS_URI"
```

预期：

```text
ROS_LOCALHOST_ONLY=1
CYCLONEDDS_URI=
```

### 笔记本终端 1：启动 DLIO，只测试 DLIO 本体

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_dlio_replay_local.sh

ros2 launch go2_lio go2_xt16_dlio_run.launch.py \
  start_inputs:=false \
  start_dlio:=true \
  start_map_filter:=false \
  start_rviz:=true \
  dlio_params_config:=/home/ceci/unitree-go2-slam-toolbox-main/tuning_configs/dlio/go2_xt16_params_baseline.yaml
```

### 笔记本终端 1：启动 DLIO，并生成 `/map_clean`

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_dlio_replay_local.sh

ros2 launch go2_lio go2_xt16_dlio_run.launch.py \
  start_inputs:=false \
  start_dlio:=true \
  start_map_filter:=true \
  start_rviz:=true \
  dlio_params_config:=/home/ceci/unitree-go2-slam-toolbox-main/tuning_configs/dlio/go2_xt16_params_baseline.yaml
```

### 笔记本终端 2：回放 bag

只播放：

```text
/lidar_points
/imu
/tf_static
```

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_dlio_replay_local.sh

BAG="$(ls -1dt /home/ceci/unitree-go2-slam-toolbox-main/bags/field_tests/*/ | head -1)"

echo "Playing ${BAG}"

ros2 bag play "${BAG}" \
  --clock \
  --rate 0.2 \
  --read-ahead-queue-size 10000 \
  --topics \
  /lidar_points \
  /imu \
  /tf_static
```

不要播放旧的 DLIO 输出：

```text
/dlio/odom_node/odom
/dlio/odom_node/path
/dlio/odom_node/pointcloud/keyframe
/tf
```

### 笔记本终端 3：监控回放

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_dlio_replay_local.sh

ros2 node list | grep dlio
ros2 topic hz /dlio/odom_node/odom
ros2 topic hz /dlio/odom_node/pointcloud/keyframe
ros2 topic info /map --verbose
ros2 topic info /map_clean --verbose
```

RViz 设置：

```text
Fixed Frame：dlio_odom

显示：
/map_clean
/dlio/odom_node/path
/dlio/odom_node/odom
/dlio/odom_node/pointcloud/deskewed
```

## 保存地图

### 笔记本终端 4：保存回放地图

当 `start_map_filter:=true` 时，保存裁剪地图：

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_dlio_replay_local.sh

mkdir -p maps/replay_tests

MAP_PATH="/home/ceci/unitree-go2-slam-toolbox-main/maps/replay_tests/baseline_rate02_$(date +%Y%m%d_%H%M%S).pcd"

ros2 service call \
  /save_map_clean_pcd \
  direct_lidar_inertial_odometry/srv/SavePCD \
  "{leaf_size: 0.10, save_path: '${MAP_PATH}'}"

ls -lh "${MAP_PATH}"
```

地图保存接口：

```text
原始 DLIO 地图：/save_pcd
裁剪 clean 地图：/save_map_clean_pcd
```

## 节点清理

### 笔记本：回放结束后清理

```bash
pkill -f rviz2 || true
pkill -f dlio_odom_node || true
pkill -f dlio_map_node || true
pkill -f dlio_map_filter_node || true
pkill -f "ros2 bag play" || true

ros2 daemon stop
```

### Jetson：一键清理

优先调用安全清理脚本：

```bash
bash \
/home/unitree/unitree-go2-slam-toolbox-main/scripts/jetson_bag_inputs/cleanup_jetson_bag_inputs.sh
```

该清理脚本使用严格 PID 和 `/proc/<pid>/cmdline` 匹配：

```text
Hesai driver:
  /hesai_ros_driver_node
  ros2 run hesai_ros_driver hesai_ros_driver_node

IMU:
  /lowstate_to_imu

twist_bridge:
  ros2 run go2_twist_bridge twist_bridge
  /go2_twist_bridge/twist_bridge

XT-16 static TF:
  /static_transform_publisher ... base_link ... hesai_lidar
```

不要使用宽泛命令：

```bash
pkill -f twist_bridge
```

原因：`go2_xt16_bag_inputs.launch.py` 的命令行中会包含：

```text
start_twist_bridge:=true
start_twist_bridge:=false
```

宽泛匹配会误杀当前 launch。

`cleanup_first:=true` 已做最小回归验证：在所有节点关闭时，launch 可以执行到 cleanup 后面的 `Cleanup: completed` 和 `GO2 XT-16 bag input stack launched`。

仅修改 `scripts/jetson_bag_inputs/*.sh` 时不需要重新编译 ROS2 包，只需重新同步脚本到 Jetson。

补充检查：

```bash
pgrep -af "hesai|lowstate_to_imu|twist_bridge|static_transform|teleop_twist|ros2 bag"
```
