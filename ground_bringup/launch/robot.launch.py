from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition

from launch import LaunchDescription


def generate_launch_description():

    # get parameters
    launch_platform = LaunchConfiguration("launch_platform")
    platform = LaunchConfiguration("platform")
    model = LaunchConfiguration("model")
    robot_namespace = LaunchConfiguration("robot_namespace")
    launch_microstrain = LaunchConfiguration("launch_microstrain")
    launch_emlid = LaunchConfiguration("launch_emlid")
    launch_zed = LaunchConfiguration("launch_zed")
    zed_model = LaunchConfiguration("zed_model")
    zed_camera_name = LaunchConfiguration("zed_camera_name")
    zed_namespace = LaunchConfiguration("zed_namespace")
    launch_velodyne = LaunchConfiguration("launch_velodyne")
    velodyne_model = LaunchConfiguration("velodyne_model")
    velodyne_rpm = LaunchConfiguration("velodyne_rpm")
    velodyne_ip = LaunchConfiguration("velodyne_ip")
    velodyne_port = LaunchConfiguration("velodyne_port")
    launch_holo_interp = LaunchConfiguration("launch_holo_interp")

    # launch platform
    platform_launch_path = PathJoinSubstitution(
        [FindPackageShare("ground_bringup"), "launch", "platform.launch.py"]
    )
    platform_launch = GroupAction(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([platform_launch_path]),
                launch_arguments={
                    "platform": platform,
                    "robot_namespace": robot_namespace,
                }.items(),
            )
        ],
        condition=IfCondition(launch_platform),
    )

    # launch sensors
    sensors_launch_path = PathJoinSubstitution(
        [FindPackageShare("ground_bringup"), "launch", "sensors.launch.py"]
    )
    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [sensors_launch_path],
        ),
        launch_arguments={
            "robot_namespace": robot_namespace,
            "launch_microstrain": launch_microstrain,
            "launch_emlid": launch_emlid,
            "launch_zed": launch_zed,
            "zed_model": zed_model,
            "zed_camera_name": zed_camera_name,
            "zed_namespace": zed_namespace,
            "launch_velodyne": launch_velodyne,
            "velodyne_model": velodyne_model,
            "velodyne_ip": velodyne_ip,
            "velodyne_port": velodyne_port,
            "velodyne_rpm": velodyne_rpm
        }.items(),
    )

    # launch transforms
    transforms_launch_path = PathJoinSubstitution(
        [FindPackageShare("ground_bringup"), "launch", "transforms.launch.py"]
    )
    transforms_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [transforms_launch_path],
        ),
        launch_arguments={
            "platform": platform,
            "model": model,
            "robot_namespace": robot_namespace,
            "zed_camera_name": zed_camera_name,
        }.items(),
    )

    # launch localization
    localization_launch_path = PathJoinSubstitution(
        [FindPackageShare("ground_bringup"), "launch", "localization.launch.py"]
    )
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [localization_launch_path],
        ),
        launch_arguments={
            "robot_namespace": robot_namespace,
        }.items(),
    )

    # launch the park-frame conversion (autonomy_park/pose, twist, TF)
    cmd_interface_launch_path = PathJoinSubstitution(
        [FindPackageShare("ground_bringup"), "launch", "cmd_interface.launch.py"]
    )
    cmd_interface_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [cmd_interface_launch_path],
        ),
        launch_arguments={
            "robot_namespace": robot_namespace,
        }.items(),
    )

    # launch holonomic interpreter
    holonomic_interpreter_launch_path = PathJoinSubstitution(
        [
            FindPackageShare("ground_bringup"),
            "launch",
            "holonomic_interpreter.launch.py",
        ]
    )
    holonomic_interpreter_launch = GroupAction(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [holonomic_interpreter_launch_path],
                ),
                launch_arguments={
                    "robot_namespace": robot_namespace,
                }.items(),
            )
        ],
        condition=IfCondition(launch_holo_interp)
    )

    return LaunchDescription(
        [   
            DeclareLaunchArgument(
                "launch_platform",
                default_value="true",
                description="Launch platform-specific control packages",
            ),
            DeclareLaunchArgument(
                "platform",
                description="Platform name: `unitree` or `clearpath`",
            ),
            DeclareLaunchArgument(
                "model",
                description="Model name: `go1`, `b1`, `husky`, or `jackal`",
            ),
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
                default_value=[robot_namespace, "_zed"],
                description="Globally unique ZED camera name",
            ),
            DeclareLaunchArgument(
                "zed_namespace",
                default_value=robot_namespace,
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
            DeclareLaunchArgument(
                "launch_holo_interp",
                default_value="true",
                description="Launch holonomic interpreter package",
            ),
            platform_launch,
            sensors_launch,
            transforms_launch,
            localization_launch,
            cmd_interface_launch,
            holonomic_interpreter_launch,
        ]
    )
