#!/usr/bin/env python3

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyPublisher
from geometry_msgs.msg import Twist


class TurnRightState(EventState):
    """
    Turns TurtleBot3 right.

    -- duration  float  Seconds to turn

    <= done
    """

    def __init__(self, duration=3.0):
        super(TurnRightState, self).__init__(
            outcomes=['done']
        )

        self._duration = duration
        self._start_time = None
        self._pause_time = None
        self._finished = False

        self._pub = ProxyPublisher({
            '/cmd_vel': Twist
        })

    def on_enter(self, userdata):

        Logger.loginfo(
            f'TurnRight: {self._duration}s'
        )

        self._start_time = self._node.get_clock().now()
        self._finished = False

    def execute(self, userdata):

        elapsed = self._node.get_clock().now() - self._start_time

        if self._finished or elapsed.nanoseconds * 1e-9 >= self._duration:
            # Stop now: on_exit only runs once the operator has approved the transition.
            if not self._finished:
                self._pub.publish('/cmd_vel', Twist())
                self._finished = True
            return 'done'

        msg = Twist()
        msg.angular.z = -0.5

        self._pub.publish('/cmd_vel', msg)

        return None

    def on_exit(self, userdata):

        self._pub.publish('/cmd_vel', Twist())

    def on_stop(self):

        self._pub.publish('/cmd_vel', Twist())

    def on_pause(self):

        self._pub.publish('/cmd_vel', Twist())
        self._pause_time = self._node.get_clock().now()

    def on_resume(self, userdata):

        # Do not count the paused time as driving time.
        self._start_time += self._node.get_clock().now() - self._pause_time
