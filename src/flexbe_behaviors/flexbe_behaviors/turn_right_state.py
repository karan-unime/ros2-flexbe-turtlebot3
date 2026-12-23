#!/usr/bin/env python3
"""TurnRightState: rotate TurtleBot3 right for a set duration."""

from rclpy.duration import Duration
from geometry_msgs.msg import Twist
from flexbe_core import EventState, Logger


class TurnRightState(EventState):
    """
    Turns TurtleBot3 right (negative angular.z) using ROS clock.

    -- duration  float  Seconds to turn

    <= done      Finished turning
    """

    def __init__(self, duration=3.0):
        super().__init__(outcomes=['done'])

        self._target_duration = Duration(seconds=duration)
        self._cmd_pub = None
        self._enter_time = None
        self._return = None

    def on_start(self):
        self._cmd_pub = self._node.create_publisher(Twist, '/cmd_vel', 10)

    def on_enter(self, userdata):
        self._enter_time = self._node.get_clock().now()
        self._return = None
        Logger.loginfo(
            f'TurnRight: {self._target_duration.nanoseconds / 1e9:.1f}s'
        )

    def execute(self, userdata):
        if self._return is not None:
            return self._return

        msg = Twist()
        msg.angular.z = -0.5
        self._cmd_pub.publish(msg)

        elapsed = self._node.get_clock().now() - self._enter_time
        if elapsed >= self._target_duration:
            self._return = 'done'
            return 'done'

        return None

    def on_exit(self, userdata):
        self._cmd_pub.publish(Twist())

    def on_stop(self):
        if self._cmd_pub is not None:
            self._cmd_pub.publish(Twist())
