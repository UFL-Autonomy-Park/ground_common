# SPDX-License-Identifier: MPL-2.0
"""
The dead man's switch for the ground robots.

The lab PC runs ``sign_of_life`` (``std_msgs/Empty`` on ``/sign_of_life`` at
5 Hz). A robot moves only while the messages keep arriving: stop that node
(Ctrl-C), or lose the network, and every robot stops within
``SIGN_OF_LIFE_TIMEOUT_S``. Judged by arrival time on the receiving computer,
so it does not depend on clock sync.
"""

from rclpy.qos import QoSProfile, ReliabilityPolicy

SIGN_OF_LIFE_TOPIC = '/sign_of_life'
SIGN_OF_LIFE_RATE_HZ = 5.0
# Three missed messages at 5 Hz
SIGN_OF_LIFE_TIMEOUT_S = 0.6
# Best effort: a late sign of life is no sign of life
SIGN_OF_LIFE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

__version__ = '1.0.0'
