from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from launch import LaunchDescription


def generate_launch_description():
    robot_namespace = LaunchConfiguration("robot_namespace")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_namespace",
                description=(
                    "Namespace for the specific robot, without a leading slash"
                ),
            ),
            # odometry/global in; autonomy_park/pose, autonomy_park/twist and
            # TF autonomy_park -> <namespace>/map out
            Node(
                package="ground_cmd_interface",
                executable="ground_cmd_interface_node",
                namespace=robot_namespace,
                name="ground_cmd_interface",
                output="screen",
                parameters=[
                    PathJoinSubstitution(
                        [FindPackageShare("ground_bringup"), "param", "park_frame.yaml"]
                    )
                ],
            ),
        ]
    )
