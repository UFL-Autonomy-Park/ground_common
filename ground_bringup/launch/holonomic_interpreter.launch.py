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
            # autonomy_park/setpoint_velocity/cmd_vel, autonomy_park/pose and
            # autonomy_park/twist in; cmd_vel out
            Node(
                package="holonomic_interpreter",
                executable="holonomic_interpreter_node",
                namespace=robot_namespace,
                name="holonomic_interpreter",
                parameters=[
                    PathJoinSubstitution(
                        [FindPackageShare("ground_bringup"), "param", "holonomic_interpreter.yaml"]
                    )
                ],
            ),
        ]
    )
