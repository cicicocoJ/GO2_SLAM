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
    start_map_filter = LaunchConfiguration("start_map_filter")
    start_rviz = LaunchConfiguration("start_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    imu_topic = LaunchConfiguration("imu_topic")
    dlio_config_file = LaunchConfiguration("dlio_config_file")
    dlio_params_config = LaunchConfiguration("dlio_params_config")
    map_filter_enable_xy = LaunchConfiguration("map_filter_enable_xy")
    map_filter_min_x = LaunchConfiguration("map_filter_min_x")
    map_filter_max_x = LaunchConfiguration("map_filter_max_x")
    map_filter_min_y = LaunchConfiguration("map_filter_min_y")
    map_filter_max_y = LaunchConfiguration("map_filter_max_y")
    map_filter_enable_robot_update_window = LaunchConfiguration(
        "map_filter_enable_robot_update_window"
    )
    map_filter_robot_pose_topic = LaunchConfiguration("map_filter_robot_pose_topic")
    map_filter_robot_update_radius = LaunchConfiguration("map_filter_robot_update_radius")
    map_filter_robot_update_min_z = LaunchConfiguration("map_filter_robot_update_min_z")
    map_filter_robot_update_max_z = LaunchConfiguration("map_filter_robot_update_max_z")
    map_filter_preserve_accumulated_map = LaunchConfiguration(
        "map_filter_preserve_accumulated_map"
    )
    map_filter_accumulated_voxel_leaf = LaunchConfiguration(
        "map_filter_accumulated_voxel_leaf"
    )
    map_filter_max_accumulated_points = LaunchConfiguration(
        "map_filter_max_accumulated_points"
    )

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
    # PCD cannot store RViz-only state such as point size, alpha, camera view,
    # or shader settings. The save services therefore keep an original PCD for
    # algorithm use and generate a separate height-rainbow RGB PCD for viewing.
    save_pcd_params = {
        "save_pcd/disable_voxel_below": 0.001,
        "save_pcd/save_original": True,
        "save_pcd/save_colored": True,
        "save_pcd/colored_suffix": "_colored",
        "save_pcd/color_mode": "height_rainbow",
        "save_pcd/use_auto_z_range": True,
        "save_pcd/color_min_z": -0.5,
        "save_pcd/color_max_z": 3.0,
        "save_pcd/auto_z_percentile_low": 1.0,
        "save_pcd/auto_z_percentile_high": 99.0,
        "save_pcd/binary_compressed": True,
    }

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
        parameters=[dlio_config_file, dlio_params_config, save_pcd_params],
        remappings=[
            ("keyframes", "/dlio/odom_node/pointcloud/keyframe"),
            ("map", "/map"),
            ("save_pcd", "/save_pcd"),
        ],
    )

    dlio_map_filter_node = Node(
        package="go2_lio",
        executable="dlio_map_filter_node",
        name="dlio_map_filter_node",
        output="screen",
        condition=IfCondition(start_map_filter),
        parameters=[{
            "input_topic": "/map",
            "output_topic": "/map_clean",
            "save_service": "/save_map_clean_pcd",
            "min_z": -0.2,
            "max_z": 3,
            "enable_xy_filter": map_filter_enable_xy,
            "min_x": map_filter_min_x,
            "max_x": map_filter_max_x,
            "min_y": map_filter_min_y,
            "max_y": map_filter_max_y,
            "enable_robot_update_window": map_filter_enable_robot_update_window,
            "robot_pose_topic": map_filter_robot_pose_topic,
            "robot_update_radius": map_filter_robot_update_radius,
            "robot_update_min_z": map_filter_robot_update_min_z,
            "robot_update_max_z": map_filter_robot_update_max_z,
            "preserve_accumulated_map": map_filter_preserve_accumulated_map,
            "accumulated_voxel_leaf": map_filter_accumulated_voxel_leaf,
            "max_accumulated_points": map_filter_max_accumulated_points,
            "voxel_leaf": 0.08,
            "enable_z_filter": True,
            "enable_voxel_filter": True,
            "enable_radius_filter": False,
            "radius_search": 0.25,
            "min_neighbors": 2,
            **save_pcd_params,
        }],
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
            "start_map_filter",
            default_value="true",
            description="Start /map -> /map_clean DLIO map cleanup node.",
        ),
        DeclareLaunchArgument(
            "map_filter_enable_xy",
            default_value="false",
            description="Enable x/y range crop in the /map -> /map_clean filter.",
        ),
        DeclareLaunchArgument("map_filter_min_x", default_value="-100.0"),
        DeclareLaunchArgument("map_filter_max_x", default_value="100.0"),
        DeclareLaunchArgument("map_filter_min_y", default_value="-100.0"),
        DeclareLaunchArgument("map_filter_max_y", default_value="100.0"),
        DeclareLaunchArgument(
            "map_filter_enable_robot_update_window",
            default_value="true",
            description=(
                "Enable robot-centered local update window for accumulated /map_clean. "
                "This limits only new updates, not final display history."
            ),
        ),
        DeclareLaunchArgument(
            "map_filter_robot_pose_topic",
            default_value="/dlio/odom_node/odom",
            description=(
                "Odometry topic used as the robot-centered update window origin. "
                "The node default is /dlio/odom; this wrapper uses the current DLIO odom topic."
            ),
        ),
        DeclareLaunchArgument(
            "map_filter_robot_update_radius",
            default_value="5.0",
            description="Radius around current robot pose allowed to add/update /map_clean.",
        ),
        DeclareLaunchArgument("map_filter_robot_update_min_z", default_value="-100.0"),
        DeclareLaunchArgument("map_filter_robot_update_max_z", default_value="100.0"),
        DeclareLaunchArgument(
            "map_filter_preserve_accumulated_map",
            default_value="true",
            description="Keep historical /map_clean voxels after the robot leaves an area.",
        ),
        DeclareLaunchArgument("map_filter_accumulated_voxel_leaf", default_value="0.08"),
        DeclareLaunchArgument("map_filter_max_accumulated_points", default_value="2000000"),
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
        dlio_map_filter_node,
        rviz_node,
    ])
