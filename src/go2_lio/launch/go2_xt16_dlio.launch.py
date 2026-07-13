import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    go2_driver_share = get_package_share_directory("go2_driver")

    start_driver = LaunchConfiguration("start_driver")
    start_imu = LaunchConfiguration("start_imu")
    start_lidar = LaunchConfiguration("start_lidar")
    lidar_start_script = LaunchConfiguration("lidar_start_script")
    start_rviz = LaunchConfiguration("start_rviz")
    publish_go2_odom_tf = LaunchConfiguration("publish_go2_odom_tf")
    publish_go2_odom_msg = LaunchConfiguration("publish_go2_odom_msg")
    start_footprint_tf = LaunchConfiguration("start_footprint_tf")

    driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_driver_share, "launch", "driver.launch.py")
        ),
        launch_arguments={
            "use_rviz": start_rviz,
            "publish_odom_tf": publish_go2_odom_tf,
            "publish_odom_msg": publish_go2_odom_msg,
            "start_footprint_tf": start_footprint_tf,
        }.items(),
        condition=IfCondition(start_driver),
    )

    # go2_driver/launch/driver.launch.py already starts lowstate_to_imu.
    # Start it here only when the full driver launch is disabled.
    standalone_imu = Node(
        package="go2_driver",
        executable="lowstate_to_imu",
        name="lowstate_to_imu_node",
        output="screen",
        condition=IfCondition(
            PythonExpression([
                "'", start_imu, "' == 'true' and '", start_driver, "' != 'true'"
            ])
        ),
    )

    start_lidar_process = ExecuteProcess(
        cmd=["bash", lidar_start_script],
        output="screen",
        condition=IfCondition(start_lidar),
    )

    lidar_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_hesai_lidar_tf",
        arguments=[
            "--x", "0.171",
            "--y", "0.0",
            "--z", "0.0908",
            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", "0.0",
            "--frame-id", "base_link",
            "--child-frame-id", "hesai_lidar",
        ],
        output="screen",
    )

    # lowstate_to_imu publishes base_link -> imu, so no duplicate static TF is
    # created here.
    #
    # This launch is the DLIO input stack. By default it runs in DLIO TF mode:
    # GO2 original odom -> base_footprint and base_footprint -> base_link TFs
    # are disabled so DLIO can own dlio_odom -> base_link without a TF conflict.
    #
    # DLIO uses /lidar_points directly because Jetson time is now synchronized
    # before starting the Hesai driver. Do not add /lidar_points_synced or a
    # timestamp-offset relay unless a new timestamp issue is proven.
    #
    # TODO: When direct_lidar_inertial_odometry is added to this workspace,
    # launch it conditionally with LaunchConfiguration("start_dlio").

    return LaunchDescription([
        DeclareLaunchArgument("start_driver", default_value="true"),
        DeclareLaunchArgument("start_imu", default_value="true"),
        DeclareLaunchArgument(
            "publish_go2_odom_tf",
            default_value="false",
            description=(
                "Publish GO2 original odom -> base_footprint TF. "
                "Default false for DLIO TF mode."
            ),
        ),
        DeclareLaunchArgument(
            "publish_go2_odom_msg",
            default_value="false",
            description=(
                "Publish GO2 original nav_msgs/Odometry on odom. "
                "Default false for DLIO TF mode."
            ),
        ),
        DeclareLaunchArgument(
            "start_footprint_tf",
            default_value="false",
            description=(
                "Start GO2 base_footprint -> base_link TF broadcaster. "
                "Default false for DLIO TF mode."
            ),
        ),
        DeclareLaunchArgument(
            "start_lidar",
            default_value="true",
            description=(
                "Start XT-16 lidar by calling the existing control script."
            ),
        ),
        DeclareLaunchArgument(
            "lidar_start_script",
            default_value=(
                "/home/ceci/unitree-go2-slam-toolbox-main/src/go2_lio/"
                "scripts/start_xt16_lidar_remote.sh"
            ),
            description=(
                "Path to the existing XT-16 lidar startup control script."
            ),
        ),
        DeclareLaunchArgument("start_dlio", default_value="false"),
        DeclareLaunchArgument("start_rviz", default_value="false"),
        driver_launch,
        standalone_imu,
        start_lidar_process,
        lidar_static_tf,
    ])
