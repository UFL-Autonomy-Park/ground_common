"""Drive one ground robot with the DualSense, on the lab PC.

    ros2 launch ground_bringup teleop.launch.py robot:=go1_01

Hold L1 and push the right stick: up is park -x, left is park -y. Needs the dead man's switch
(ros2 run ground_sign_of_life sign_of_life) running. Tested only on the Go1.
"""
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from launch import LaunchDescription


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare("ground_bringup"), "param", "dualsense.yaml"])
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot", description="The robot's namespace, e.g. go1_01"),
            Node(package="joy", executable="joy_node", name="joy", parameters=[params]),
            Node(
                package="ground_teleop",
                executable="teleop_node",
                name="teleop",
                namespace=LaunchConfiguration("robot"),
                output="screen",
                parameters=[params],
            ),
        ]
    )
