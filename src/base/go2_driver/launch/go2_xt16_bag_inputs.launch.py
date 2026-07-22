#!/usr/bin/env python3

import os
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def _run_checked(command, label):
    print("%s: running" % label, flush=True)
    subprocess.run(command, check=True)
    print("%s: completed" % label, flush=True)


def _launch_setup(context, *args, **kwargs):
    require_time_sync = _as_bool(LaunchConfiguration("require_time_sync").perform(context))
    cleanup_first = _as_bool(LaunchConfiguration("cleanup_first").perform(context))
    start_lidar = _as_bool(LaunchConfiguration("start_lidar").perform(context))
    start_imu = _as_bool(LaunchConfiguration("start_imu").perform(context))
    start_twist_bridge = _as_bool(LaunchConfiguration("start_twist_bridge").perform(context))
    publish_lidar_tf = _as_bool(LaunchConfiguration("publish_lidar_tf").perform(context))

    lidar_start_script = LaunchConfiguration("lidar_start_script").perform(context)
    time_check_script = LaunchConfiguration("time_check_script").perform(context)
    cleanup_script = LaunchConfiguration("cleanup_script").perform(context)

    if require_time_sync:
        if not os.path.isfile(time_check_script):
            raise RuntimeError("time_check_script does not exist: %s" % time_check_script)
        _run_checked(["bash", time_check_script], "Time check")
    else:
        print("Time check: skipped by require_time_sync:=false", flush=True)

    if cleanup_first:
        if not os.path.isfile(cleanup_script):
            raise RuntimeError("cleanup_script does not exist: %s" % cleanup_script)
        _run_checked(["bash", cleanup_script], "Cleanup")
    else:
        print("Cleanup: skipped by cleanup_first:=false", flush=True)

    actions = [
        LogInfo(msg="Time check: passed" if require_time_sync else "Time check: skipped"),
        LogInfo(msg="Cleanup: completed" if cleanup_first else "Cleanup: skipped"),
    ]

    if start_lidar:
        if not os.path.isfile(lidar_start_script):
            raise RuntimeError("lidar_start_script does not exist: %s" % lidar_start_script)
        actions.extend([
            LogInfo(msg="Hesai: starting"),
            ExecuteProcess(
                cmd=["bash", lidar_start_script],
                output="screen",
            ),
        ])

    if start_imu:
        actions.extend([
            TimerAction(
                period=2.0,
                actions=[
                    LogInfo(msg="IMU converter: starting"),
                    Node(
                        package="go2_driver",
                        executable="lowstate_to_imu",
                        name="lowstate_to_imu_node",
                        output="screen",
                    ),
                ],
            ),
        ])

    if start_twist_bridge:
        actions.extend([
            TimerAction(
                period=3.0,
                actions=[
                    LogInfo(msg="Twist bridge: starting"),
                    Node(
                        package="go2_twist_bridge",
                        executable="twist_bridge",
                        name="twist_bridge_node_cpp",
                        output="screen",
                    ),
                ],
            ),
        ])

    if publish_lidar_tf:
        actions.extend([
            TimerAction(
                period=4.0,
                actions=[
                    LogInfo(msg="Static TF: publishing base_link -> hesai_lidar"),
                    Node(
                        package="tf2_ros",
                        executable="static_transform_publisher",
                        name="base_to_hesai_lidar_tf",
                        arguments=[
                            "0.171", "0.0", "0.0908",
                            "0.0", "0.0", "0.70710678", "0.70710678",
                            "base_link", "hesai_lidar",
                        ],
                        output="screen",
                    ),
                ],
            ),
        ])

    actions.append(LogInfo(msg=[
        "\nGO2 XT-16 bag input stack launched. In another Jetson terminal, verify:\n",
        "  ros2 topic info /lidar_points --verbose\n",
        "  ros2 topic hz /lidar_points\n",
        "  ros2 topic info /imu --verbose\n",
        "  ros2 topic hz /imu\n",
        "  ros2 topic info /tf_static --verbose\n",
        "  ros2 topic info /cmd_vel --verbose\n",
        "  ros2 topic info /api/sport/request --verbose\n",
    ]))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "require_time_sync",
            default_value="true",
            description="Fail closed unless Jetson time was synchronized for this boot.",
        ),
        DeclareLaunchArgument(
            "cleanup_first",
            default_value="true",
            description="Run the safe GO2 XT-16 bag input cleanup script before starting nodes.",
        ),
        DeclareLaunchArgument("start_lidar", default_value="true"),
        DeclareLaunchArgument("start_imu", default_value="true"),
        DeclareLaunchArgument("start_twist_bridge", default_value="true"),
        DeclareLaunchArgument("publish_lidar_tf", default_value="true"),
        DeclareLaunchArgument(
            "lidar_start_script",
            default_value="/home/unitree/go2_bridge_ws/scripts/start_hesai_lidar.sh",
            description="Jetson-local Hesai XT-16 startup script.",
        ),
        DeclareLaunchArgument(
            "time_check_script",
            default_value="/home/unitree/unitree-go2-slam-toolbox-main/scripts/jetson_time/check_jetson_time_ready.sh",
            description="Jetson-local fail-closed time readiness check script.",
        ),
        DeclareLaunchArgument(
            "cleanup_script",
            default_value="/home/unitree/unitree-go2-slam-toolbox-main/scripts/jetson_bag_inputs/cleanup_jetson_bag_inputs.sh",
            description="Jetson-local safe cleanup script for this bag input workflow.",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
