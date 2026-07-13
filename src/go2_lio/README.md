# 终端1
cd /home/ceci/unitree-go2-slam-toolbox-main
bash scripts/launch_go2_xt16_dlio_inputs.sh
# 终端 2：DLIO + RViz
source scripts/env_go2_cyclone.sh
ros2 launch go2_lio go2_xt16_dlio_run.launch.py start_inputs:=false start_rviz:=true
# 终端3
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_cyclone.sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard

pkill -f dlio || true
pkill -f go2_xt16_dlio || true
pkill -f launch_go2_xt16_dlio_inputs || true

# GO2 + XT-16 + IMU + DLIO

本包用于建立 Unitree GO2、Hesai XT-16、GO2 内置 IMU 与 DLIO 的独立
3D SLAM 分支。当前阶段只准备驱动、输入话题、静态外参和后续 DLIO 接口，
尚不启动 DLIO 本体。

现有 GO2 自带雷达 2D SLAM 是稳定主线，本包不修改或替代该主线。

## 输入

```text
/lidar_points    sensor_msgs/msg/PointCloud2
/imu             sensor_msgs/msg/Imu
```

所需 TF：

```text
base_link -> hesai_lidar
base_link -> imu
```

`go2_driver` 中已确认 executable `lowstate_to_imu`（节点名
`lowstate_to_imu_node`）发布 `/imu` 和 `base_link -> imu`。现有
`go2_driver/launch/driver.launch.py` 已启动该 executable，因此默认启动完整
driver 时不会再次单独启动它。若使用 `start_driver:=false start_imu:=true`，
本包会单独启动该 executable。

## 编译与第一阶段运行

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
colcon build --symlink-install
source install/setup.bash
ros2 launch go2_lio go2_xt16_dlio.launch.py start_dlio:=false
```

可用参数及默认值：

```text
start_driver:=true
start_imu:=true
start_lidar:=true
lidar_start_script:=/home/ceci/unitree-go2-slam-toolbox-main/src/go2_lio/scripts/start_xt16_lidar_remote.sh
start_dlio:=false
start_rviz:=false
```

当前 `start_dlio` 仅为后续接入预留。`start_rviz` 会传递给现有 driver
launch。注意：现有 driver launch 总会启动 IMU 转换节点，因此
`start_driver:=true start_imu:=false` 无法单独关闭 IMU；要只运行本包的
静态外参，可同时设置 `start_driver:=false start_imu:=false`。

## Required local DDS environment

The local GO2 driver nodes must run with Unitree CycloneDDS settings.

Do not launch this stack in a plain ROS2 Humble terminal, otherwise nodes such
as `driver`, `lowstate_to_imu`, `footprint_to_link`, and `twist_bridge` may fail
because Fast DDS is used by default.

Use:

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
bash scripts/launch_go2_xt16_dlio_inputs.sh
```

For another terminal used to check topics:

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_cyclone.sh
bash src/go2_lio/scripts/check_dlio_inputs.sh
```

Expected topics:

```text
/lidar_points
/imu
/lf/lowstate
```

Expected types:

```text
/lidar_points    sensor_msgs/msg/PointCloud2
/imu             sensor_msgs/msg/Imu
```

Current measured lidar status:

```text
/lidar_points publisher: hesai_ros_driver_node
/lidar_points frequency: about 6.45 Hz
```

If `/lidar_points` exists but GO2 nodes fail, check:

```bash
echo $RMW_IMPLEMENTATION
```

It must be:

```text
rmw_cyclonedds_cpp
```

## IMU topic choice

For DLIO, use the GO2 main body IMU converted from `/lf/lowstate`:

```text
/imu
```

Do not use `/utlidar/imu` as the first choice. `/utlidar/imu` is more likely
related to the built-in Unitree LiDAR IMU, not the main body IMU.

Expected DLIO inputs:

```text
/lidar_points    sensor_msgs/msg/PointCloud2
/imu             sensor_msgs/msg/Imu
```

## Jetson time sync

The XT-16 driver runs on Jetson in:

```text
/home/unitree/hesai_ws
```

The XT-16 `/lidar_points.header.stamp` follows the Jetson system time.

Observed:

```text
Jetson date +%s      ≈ /lidar_points.header.stamp.sec
Local PC date +%s    ≈ /imu.header.stamp.sec
```

Therefore, the correct fix is to synchronize Jetson system time before starting
the Hesai driver. DLIO cannot run when LiDAR and IMU timestamps are in different
time bases.

Use Unix epoch based synchronization:

```bash
LOCAL_EPOCH="$(date +%s)"
ssh unitree@192.168.123.18 "sudo date -s '@${LOCAL_EPOCH}'"
```

Do not use timezone-dependent strings such as `2026-07-10 09:44:26` for
automatic sync.

The XT-16 startup wrapper first compares the local PC epoch with the Jetson
epoch. If the difference is 3 seconds or less, it skips `sudo date` entirely. If
the difference is larger than 3 seconds, it uses non-interactive passwordless
sudo:

```bash
sudo -n /usr/bin/date -s '@<local_epoch>'
```

The wrapper intentionally does not use interactive `ssh -tt sudo date`, because
that can block ROS launch. If synchronization fails, or if the Jetson and local
PC epoch values still differ by more than 3 seconds after sync, the wrapper
exits without starting the lidar. Configure an SSH key and passwordless sudo
permission for `/usr/bin/date` for unattended startup.

Check:

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_cyclone.sh
bash src/go2_lio/scripts/check_time_sync.sh
```

Before starting DLIO, verify:

```bash
date +%s
ssh unitree@192.168.123.18 "date +%s"
ros2 topic echo /lidar_points --once --field header
ros2 topic echo /imu --once --field header
```

Expected:

```text
/lidar_points.header.stamp.sec and /imu.header.stamp.sec should be close.
```

If the Jetson time becomes wrong again after reboot, this wrapper-based sync is
expected to fix it each time before lidar startup.

## XT-16 driver location

The Hesai XT-16 driver source is not in this workspace.

Actual driver workspace on Jetson:

```text
/home/unitree/hesai_ws
```

This package only calls a startup script to control that driver. Therefore,
`go2_xt16_dlio.launch.py` does not include `hesai_ros_driver` directly.

The local wrapper reads the shared network configuration:

```text
/home/ceci/GO2_Project/go2_bridge_ws/scripts/go2_network.env
```

It uses the wired lidar network values `JETSON_LIDAR_IP=192.168.123.18` and
`XT16_IP=192.168.123.20`. It intentionally does not use the Jetson Wi-Fi address
for lidar startup. The wrapper then runs the confirmed Jetson-side control
script:

```text
/home/unitree/go2_bridge_ws/scripts/start_hesai_lidar.sh
```

The user, host and paths can be overridden before launch:

```bash
export JETSON_USER=unitree
export JETSON_HOST=192.168.123.18
export NETWORK_ENV=/home/ceci/GO2_Project/go2_bridge_ws/scripts/go2_network.env
export HESAI_WS=/home/unitree/hesai_ws
export REMOTE_START_SCRIPT=/home/unitree/go2_bridge_ws/scripts/start_hesai_lidar.sh
```

SSH key authentication should be configured so launch does not wait for an
interactive password.

Expected lidar topic:

```text
/lidar_points
```

Check:

```bash
ros2 topic info /lidar_points
ros2 topic hz /lidar_points
ros2 topic echo /lidar_points --once --field header
```

If `/lidar_points` is unknown, the XT-16 driver has not started successfully.

Launch the driver and input preparation with:

```bash
ros2 launch go2_lio go2_xt16_dlio.launch.py start_lidar:=true start_dlio:=false
```

The wrapper starts the remote driver and exits after the Jetson-side script has
created its background process. ROS 2 domain, RMW and network configuration
must still match between the local computer and Jetson.

## Before starting DLIO

Do not start DLIO until the following are true:

```text
/lidar_points    sensor_msgs/msg/PointCloud2
/imu             sensor_msgs/msg/Imu
base_link -> hesai_lidar
base_link -> imu
```

LiDAR and IMU timestamps must be close.

Run:

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_cyclone.sh
bash src/go2_lio/scripts/check_lio_ready.sh
```

Jetson RTC may remain at 1970 after reboot. Therefore, the XT-16 remote startup
wrapper syncs Jetson system time from the local PC before starting the Hesai
driver.

## DLIO ROS 2 integration

DLIO is cloned into this workspace as:

```text
src/direct_lidar_inertial_odometry
```

Use the ROS 2 branch:

```text
feature/ros2
```

Install DLIO build dependencies:

```bash
sudo apt update
sudo apt install -y libomp-dev libpcl-dev libeigen3-dev ros-humble-pcl-ros
```

GO2-specific DLIO config files are copied instead of editing upstream defaults:

```text
src/direct_lidar_inertial_odometry/cfg/go2_xt16_dlio.yaml
src/direct_lidar_inertial_odometry/cfg/go2_xt16_params.yaml
```

The official ROS 2 launch file is:

```text
src/direct_lidar_inertial_odometry/launch/dlio.launch.py
```

That launch file accepts `rviz`, `pointcloud_topic`, and `imu_topic`, but it
hardcodes the default config files. The GO2 wrapper therefore starts the same
official DLIO executables directly with the GO2-specific config files:

```text
src/go2_lio/launch/go2_xt16_dlio_run.launch.py
```

DLIO input topics:

```text
pointcloud_topic: /lidar_points
imu_topic:        /imu
```

Do not use `/lidar_points_synced` or a `+28800` timestamp compensation relay.
The correct fix is Jetson epoch synchronization before starting the Hesai
driver.

Run DLIO only after `check_lio_ready.sh` passes:

```bash
ros2 launch go2_lio go2_xt16_dlio_run.launch.py start_inputs:=false start_rviz:=true
```

## XT-16 yaw calibration

In ROS, `base_link` should follow this convention:

```text
x: forward
y: left
z: up
```

In RViz:

```text
red: x
green: y
blue: z
```

If the red x-axis of `base_link` points to the physical left side of the dog
instead of the dog head/front, the LiDAR/base yaw extrinsic is probably wrong
by about 90 degrees.

The measured correct XT-16 yaw for GO2 + XT-16 + DLIO is:

```text
base_link -> hesai_lidar yaw = +1.5708 rad
```

This correction is required because with yaw=0, RViz showed the `base_link` red
x-axis pointing to the physical left side of the dog. With yaw=+90 deg, the red
x-axis points to the GO2 head/front, which matches the ROS convention.

The default DLIO workflow now uses this +90 deg yaw calibration automatically.
No manual `xt16_yaw:=1.5708` argument is required anymore.

The static TF `base_link -> hesai_lidar` and the DLIO
`extrinsics/baselink2lidar/R` config must use the same yaw.

Default input launch:

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
bash scripts/launch_go2_xt16_dlio_inputs.sh
```

Default DLIO + RViz launch:

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_cyclone.sh
ros2 launch go2_lio go2_xt16_dlio_run.launch.py start_inputs:=false start_rviz:=true
```

For testing only, yaw can still be overridden:

```bash
bash scripts/launch_go2_xt16_dlio_inputs.sh xt16_yaw:=0.0
bash scripts/launch_go2_xt16_dlio_inputs.sh xt16_yaw:=-1.5708
```

Manual RViz check:

```text
Fixed Frame: dlio_odom
base_link red x-axis should point to the GO2 head/front
base_link green y-axis should point to the GO2 left side
base_link blue z-axis should point upward
RobotModel dog head should face the correct direction
When the dog walks forward, RViz motion should follow the forward direction
```

Diagnostic script:

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_cyclone.sh
bash src/go2_lio/scripts/check_frame_alignment.sh
```

## DLIO runtime diagnosis

DLIO can start with the GO2 wrapper when `direct_lidar_inertial_odometry` is
built successfully. The expected startup banner is:

```text
Direct LiDAR-Inertial Odometry v1.1.1
```

At this stage, startup alone is not enough. Runtime output still needs to be
validated before trusting odometry or maps. Known symptoms to check include:

```text
Sensor Rates: Hesai @ ... Hz, IMU @ ... Hz
Accel Bias close to limits such as -5, -5, 5
Distance Traveled growing while the robot is static
```

Use the runtime diagnosis script while DLIO is running:

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source scripts/env_go2_cyclone.sh
bash src/go2_lio/scripts/check_dlio_runtime.sh
```

The script dumps current DLIO parameters to:

```text
/tmp/dlio_odom_params.yaml
/tmp/dlio_map_params.yaml
```

Expected input decision:

```text
pointcloud_topic: /lidar_points
imu_topic:        /imu
```

If DLIO reports an IMU rate that is far from `ros2 topic hz /imu`, check launch
remapping and parameter files first. If the robot is static but DLIO distance
grows quickly, check IMU axis convention, LiDAR-IMU/base extrinsics, and
timestamp synchronization.

## 检查输入

启动相关驱动后，在另一个已 source 工作空间的终端执行：

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main
source install/setup.bash
bash src/go2_lio/scripts/check_dlio_inputs.sh
```

脚本检查 `/lidar_points`、`/imu`、`/lf/lowstate`、消息频率、消息内容和
`base_link -> hesai_lidar` TF。每项频率和 TF 检查均会自动超时退出。
也可单独检查 IMU TF：

```bash
timeout 5 ros2 run tf2_ros tf2_echo base_link imu
```

## 后续接入 DLIO

```bash
cd /home/ceci/unitree-go2-slam-toolbox-main/src
git clone https://github.com/vectr-ucla/direct_lidar_inertial_odometry.git -b feature/ros2
```

依赖安装并成功编译后，再修改本包 launch，将 DLIO 节点挂接到
`start_dlio` 条件。目前不假设该包已经存在。
