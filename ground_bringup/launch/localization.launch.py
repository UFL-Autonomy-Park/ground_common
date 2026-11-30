import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from launch import LaunchDescription


def park_origin():
    """The park origin from park_frame.yaml, the only copy of it."""
    path = os.path.join(get_package_share_directory("ground_bringup"), "param", "park_frame.yaml")
    with open(path) as f:
        params = yaml.safe_load(f)["/**"]["ros__parameters"]
    return float(params["origin_lat_deg"]), float(params["origin_lon_deg"])


def generate_launch_description():
    robot_namespace = LaunchConfiguration("robot_namespace")

    localization_params = os.path.join(
        get_package_share_directory("ground_bringup"), "param", "localization.yaml"
    )
    origin_lat_deg, origin_lon_deg = park_origin()

    # <namespace>/map: east, north, up at the park origin (localization.yaml,
    # navsat_transform). ground_cmd_interface rotates it into autonomy_park
    map_frame = ParameterValue([robot_namespace, "/map"], value_type=str)
    odom_frame = ParameterValue([robot_namespace, "/odom"], value_type=str)
    base_link_frame = ParameterValue([robot_namespace, "/base_link"], value_type=str)

    ekf_local_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_local",
        namespace=robot_namespace,
        output="screen",
        parameters=[
            localization_params,
            {"map_frame": map_frame},
            {"odom_frame": odom_frame},
            {"base_link_frame": base_link_frame},
            {"world_frame": odom_frame},
        ],
        remappings=[("odometry/filtered", "odometry/local")],
    )
    ekf_global_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_global",
        namespace=robot_namespace,
        output="screen",
        parameters=[
            localization_params,
            {"map_frame": map_frame},
            {"odom_frame": odom_frame},
            {"base_link_frame": base_link_frame},
            {"world_frame": map_frame},
        ],
        remappings=[("odometry/filtered", "odometry/global")],
    )
    navsat_transform_node = Node(
        package="robot_localization",
        executable="navsat_transform_node",
        name="navsat_transform",
        namespace=robot_namespace,
        output="screen",
        parameters=[
            localization_params,
            # Yaw 0: the map frame's x points east
            {"datum": [origin_lat_deg, origin_lon_deg, 0.0]},
        ],
        remappings=[
            ("imu", "sensors/imu/data"),
            ("gps/fix", "sensors/gps/fix"),
            ("gps/filtered", "sensors/gps/filtered"),
            ("odometry/filtered", "odometry/global"),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_namespace",
                description="Namespace for platform, TF prefix",
            ),
            ekf_local_node,
            ekf_global_node,
            navsat_transform_node,
        ]
    )
