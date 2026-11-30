from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

from launch import LaunchDescription


def generate_launch_description():

    robot_namespace = LaunchConfiguration("robot_namespace")

    # Microstrain
    launch_microstrain = LaunchConfiguration("launch_microstrain")
    microstrain_launch_path = PathJoinSubstitution(
        [
            FindPackageShare("microstrain_inertial_driver"),
            "launch",
            "microstrain_launch.py",
        ]
    )
    microstrain_param = PathJoinSubstitution(
        [
            FindPackageShare("ground_bringup"),
            "param",
            "microstrain_inertial_driver.yaml",
        ]
    )
    imu_namespace = PathJoinSubstitution([robot_namespace, "sensors", "imu"])

    # Generate a temporary parameter file
    configured_microstrain_param = RewrittenYaml(
        source_file=microstrain_param,
        param_rewrites={
            "frame_id": [robot_namespace, "/imu_link"],
        },
        convert_types=True,
    )

    microstrain_imu = GroupAction(
        [
            SetRemap("imu/data", "data"),
            SetRemap("/moving_ang", "moving_ang"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([microstrain_launch_path]),
                launch_arguments={
                    "namespace": imu_namespace,
                    "params_file": configured_microstrain_param,
                    "configure": "true",
                    "activate": "true",
                }.items(),
            ),
        ],
        condition=IfCondition(launch_microstrain),
    )

    # Emlid GPS
    launch_emlid = LaunchConfiguration("launch_emlid")
    emlid_param = PathJoinSubstitution(
        [FindPackageShare("ground_bringup"), "param", "emlid_interface.yaml"]
    )
    navsat_frame = ParameterValue(
        [robot_namespace, "/navsat_link"],
        value_type=str,
    )
    emlid_gps = Node(
        package="emlid_interface",
        executable="emlid_interface_node",
        name="emlid_interface",
        namespace=robot_namespace,
        parameters=[emlid_param, {"navsat_link_id": navsat_frame}],
        remappings=[("rtk/fix", "sensors/gps/fix")],
        condition=IfCondition(launch_emlid),
        # emlid_interface exits when /dev/emlid is missing or fails (it was
        # unplugged, or lost power, e.g. the Go1's accessories plugged in
        # after the Jetson): retry until it is back
        respawn=True,
        respawn_delay=2.0,
    )

    # Zed 2i
    launch_zed = LaunchConfiguration("launch_zed")
    zed_model = LaunchConfiguration("zed_model")
    zed_camera_name = LaunchConfiguration("zed_camera_name")
    zed_namespace = LaunchConfiguration("zed_namespace")
    zed_stereo_camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("zed_wrapper"),
                    "launch",
                    "zed_camera.launch.py",
                ]
            )
        ),
        condition=IfCondition(launch_zed),
        launch_arguments={
            "camera_model": zed_model,
            "camera_name": zed_camera_name,
            "namespace": zed_namespace,
            "publish_tf": "false",
            "publish_map_tf": "false",
        }.items(),
    )

    # Velodyne LiDAR
    launch_velodyne = LaunchConfiguration("launch_velodyne")
    velodyne_model = LaunchConfiguration("velodyne_model")
    velodyne_ip = LaunchConfiguration("velodyne_ip")
    velodyne_port = LaunchConfiguration("velodyne_port")
    velodyne_rpm = LaunchConfiguration("velodyne_rpm")

    velodyne_driver_params = PathJoinSubstitution(
        [
            FindPackageShare("velodyne_driver"),
            "config",
            "VLP16-velodyne_driver_node-params.yaml",
        ]
    )

    velodyne_transform_params = PathJoinSubstitution(
        [
            FindPackageShare("velodyne_pointcloud"),
            "config",
            "VLP16-velodyne_transform_node-params.yaml",
        ]
    )

    velodyne_calibration = PathJoinSubstitution(
        [
            FindPackageShare("velodyne_pointcloud"),
            "params",
            "VLP16db.yaml",
        ]
    )

    velodyne_laserscan_params = PathJoinSubstitution(
        [
            FindPackageShare("velodyne_laserscan"),
            "config",
            "default-velodyne_laserscan_node-params.yaml",
        ]
    )

    velodyne_frame = ParameterValue(
        [robot_namespace, "/velodyne"],
        value_type=str,
    )

    velodyne_driver = Node(
        package="velodyne_driver",
        executable="velodyne_driver_node",
        namespace=robot_namespace,
        output="screen",
        parameters=[
            velodyne_driver_params,
            {
                "model": velodyne_model,
                "device_ip": velodyne_ip,
                "frame_id": velodyne_frame,
                "rpm": velodyne_rpm,
                "port": velodyne_port
            },
        ],
        remappings=[
            ("velodyne_packets", "sensors/lidar/packets"),
        ],
        condition=IfCondition(launch_velodyne),
    )

    velodyne_transform = Node(
        package="velodyne_pointcloud",
        executable="velodyne_transform_node",
        namespace=robot_namespace,
        output="screen",
        parameters=[
            velodyne_transform_params,
            {
                "model": velodyne_model,
                "calibration": velodyne_calibration,
            },
        ],
        remappings=[
            ("velodyne_packets", "sensors/lidar/packets"),
            ("velodyne_points", "sensors/lidar/points"),
        ],
        condition=IfCondition(launch_velodyne),
    )

    velodyne_laserscan = Node(
        package="velodyne_laserscan",
        executable="velodyne_laserscan_node",
        namespace=robot_namespace,
        output="screen",
        parameters=[velodyne_laserscan_params],
        remappings=[
            ("velodyne_points", "sensors/lidar/points"),
            ("scan", "sensors/lidar/scan"),
        ],
        condition=IfCondition(launch_velodyne),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_namespace",
                description=(
                    "Namespace for the specific robot, without a leading slash"
                ),
            ),
            DeclareLaunchArgument(
                "launch_microstrain",
                default_value="true",
                description="Launch Microstrain IMU",
            ),
            DeclareLaunchArgument(
                "launch_emlid",
                default_value="true",
                description="Launch Emlid GPS",
            ),
            DeclareLaunchArgument(
                "launch_zed",
                default_value="false",
                description="Launch the ZED camera wrapper",
            ),
            DeclareLaunchArgument(
                "zed_model",
                default_value="zed2i",
                description="ZED camera model",
            ),
            DeclareLaunchArgument(
                "zed_camera_name",
                default_value="zed",
                description="ZED camera name",
            ),
            DeclareLaunchArgument(
                "zed_namespace",
                default_value="robot_zed",
                description="Optional ZED namespace",
            ),
            DeclareLaunchArgument(
                "launch_velodyne",
                default_value="true",
                description="Launch Velodyne LiDAR",
            ),
            DeclareLaunchArgument(
                "velodyne_model",
                default_value="VLP16",
                description="Velodyne model",
            ),
            DeclareLaunchArgument(
                "velodyne_ip",
                default_value="192.168.3.201",
                description="IP to reach LiDAR",
            ),
            DeclareLaunchArgument(
                "velodyne_port",
                default_value="2368",
                description="Port to reach LiDAR",
            ),
            DeclareLaunchArgument(
                "velodyne_rpm",
                default_value="600.0",
                description="RPM for LiDAR",
            ),
            microstrain_imu,
            emlid_gps,
            zed_stereo_camera,
            velodyne_driver,
            velodyne_transform,
            velodyne_laserscan,
        ]
    )
