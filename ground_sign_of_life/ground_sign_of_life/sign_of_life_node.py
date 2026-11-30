# SPDX-License-Identifier: MPL-2.0
"""
Publish the sign of life, on the lab PC, while the ground robots may move.

    ros2 run ground_sign_of_life sign_of_life

Ctrl-C stops every robot listening.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty

from ground_sign_of_life import SIGN_OF_LIFE_QOS, SIGN_OF_LIFE_RATE_HZ, SIGN_OF_LIFE_TOPIC


class SignOfLife(Node):
    """Publish ``std_msgs/Empty`` on ``/sign_of_life`` at 5 Hz."""

    def __init__(self) -> None:
        super().__init__('sign_of_life')
        self.publisher = self.create_publisher(Empty, SIGN_OF_LIFE_TOPIC, SIGN_OF_LIFE_QOS)
        self.create_timer(1.0 / SIGN_OF_LIFE_RATE_HZ, lambda: self.publisher.publish(Empty()))
        self.get_logger().info(
            f'Publishing {SIGN_OF_LIFE_TOPIC} at {SIGN_OF_LIFE_RATE_HZ:g} Hz: '
            'the ground robots may move. Ctrl-C stops them.')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SignOfLife()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
