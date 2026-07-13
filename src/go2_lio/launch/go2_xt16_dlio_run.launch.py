import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    go2_lio_share = get_package_share_directory("go2_lio")
    rviz_config_path = os.path.join(
        go2_lio_share, "rviz", "go2_xt16_dlio.rviz"
    )

    start_inputs = LaunchConfiguration("start_inputs")
    start_dlio = LaunchConfiguration("start_dlio")
    start_rviz = LaunchConfiguration("start_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    imu_topic = LaunchConfiguration("imu_topic")
    dlio_config_file = LaunchConfiguration("dlio_config_file")
    dlio_params_config = LaunchConfiguration("dlio_params_config")

    inputs_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_lio_share, "launch", "go2_xt16_dlio.launch.py")
        ),
        launch_arguments={
            "start_driver": "true",
            "start_imu": "true",
            "start_lidar": "true",
            "start_dlio": "false",
            "start_rviz": "false",
        }.items(),
        condition=IfCondition(start_inputs),
    )

    # Default GO2 XT-16 DLIO config uses +90 deg lidar yaw calibration.
    # This must match go2_xt16_dlio.launch.py xt16_yaw default.
    #
    # The official DLIO ROS 2 launch currently hardcodes cfg/dlio.yaml and
    # cfg/params.yaml. This wrapper starts the same official DLIO executables
    # directly so GO2 can use copied GO2-specific config files without editing
    # the upstream defaults.
    #
    # DLIO uses /lidar_points directly because Jetson time is synchronized
    # before starting the Hesai driver. Do not use /lidar_points_synced here.
    dlio_odom_node = Node(
        package="direct_lidar_inertial_odometry",
        executable="dlio_odom_node",
        name="dlio_odom_node",
        output="screen",
        condition=IfCondition(start_dlio),
        parameters=[dlio_config_file, dlio_params_config],
        remappings=[
            ("pointcloud", pointcloud_topic),
            ("imu", imu_topic),
            ("odom", "dlio/odom_node/odom"),
            ("pose", "dlio/odom_node/pose"),
            ("path", "dlio/odom_node/path"),
            ("kf_pose", "dlio/odom_node/keyframes"),
            ("kf_cloud", "dlio/odom_node/pointcloud/keyframe"),
            ("deskewed", "dlio/odom_node/pointcloud/deskewed"),
        ],
    )

    dlio_map_node = Node(
        package="direct_lidar_inertial_odometry",
        executable="dlio_map_node",
        name="dlio_map_node",
        output="screen",
        condition=IfCondition(start_dlio),
        parameters=[dlio_config_file, dlio_params_config],
        remappings=[
            ("keyframes", "/dlio/odom_node/pointcloud/keyframe"),
            ("map", "/map"),
            ("save_pcd", "/save_pcd"),
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_dlio",
        arguments=["-d", rviz_config],
        output="screen",
        condition=IfCondition(start_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "start_inputs",
            default_value="false",
            description=(
                "Start GO2 driver, IMU conversion, XT-16 lidar and TF before "
                "DLIO. Keep false when the input stack is already running."
            ),
        ),
        DeclareLaunchArgument(
            "start_dlio",
            default_value="true",
            description="Start DLIO odometry and mapping nodes.",
        ),
        DeclareLaunchArgument(
            "start_rviz",
            default_value="true",
            description="Start RViz2 with the GO2 XT-16 DLIO visualization.",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=rviz_config_path,
            description="RViz2 config file for GO2 XT-16 DLIO visualization.",
        ),
        DeclareLaunchArgument("pointcloud_topic", default_value="/lidar_points"),
        DeclareLaunchArgument("imu_topic", default_value="/imu"),
        DeclareLaunchArgument(
            "dlio_config_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("direct_lidar_inertial_odometry"),
                "cfg",
                "go2_xt16_dlio.yaml",
            ]),
            description="DLIO config file. Keep consistent with XT-16 static TF yaw.",
        ),
        DeclareLaunchArgument(
            "dlio_params_config",
            default_value=PathJoinSubstitution([
                FindPackageShare("direct_lidar_inertial_odometry"),
                "cfg",
                "go2_xt16_params.yaml",
            ]),
        ),
        inputs_launch,
        dlio_odom_node,
        dlio_map_node,
        rviz_node,
    ])
