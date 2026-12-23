#!/usr/bin/env python3
"""StopRobotState: publish zero velocity to stop TurtleBot3."""

from geometry_msgs.msg import Twist
from flexbe_core import EventState, Logger


class StopRobotState(EventState):
    """
    Stops TurtleBot3 by publishing zero Twist.

    <= done  Robot stopped
    """

    def __init__(self):
        super().__init__(outcomes=['done'])

        self._cmd_pub = None

    def on_start(self):
        self._cmd_pub = self._node.create_publisher(Twist, '/cmd_vel', 10)

    def on_enter(self, userdata):
        Logger.loginfo('Stopping robot')
        self._cmd_pub.publish(Twist())

    def execute(self, userdata):
        return 'done'

    def on_stop(self):
        if self._cmd_pub is not None:
            self._cmd_pub.publish(Twist())
