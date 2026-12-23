#!/usr/bin/env python3

import math
from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyPublisher
from flexbe_core.proxy import ProxySubscriberCached
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from flexbe_behaviors.turn_control import heading_error
from flexbe_behaviors.turn_control import hold_heading
from flexbe_behaviors.turn_control import OdomWatch
from flexbe_behaviors.turn_control import TurnControl
from flexbe_behaviors.turn_control import yaw_from_quaternion

# If the direction is not right after so many corrections, the state gives up.
MAX_CORRECTIONS = 100


class MoveForwardState(EventState):
    """
    Moves TurtleBot3 forward and keeps its heading with /odom.

    Without new /odom data the robot stands still, and that time does not count.
    Braking twists the robot a little. It turns back to its heading before the
    state returns done. If that fails, the robot stays stopped without done.

    -- speed     float  Linear speed in m/s
    -- duration  float  Seconds to drive

    <= done
    """

    def __init__(self, speed=0.2, duration=3.0):
        super(MoveForwardState, self).__init__(
            outcomes=['done']
        )

        self._speed = speed
        self._duration = duration
        self._driven = 0.0
        self._last_time = None
        self._watch = None
        self._heading = None
        self._correction = None
        self._corrections = 0
        self._finished = False
        self._waiting = False

        self._pub = ProxyPublisher({
            '/cmd_vel': Twist
        })
        self._sub = ProxySubscriberCached({'/odom': Odometry}, inst_id=id(self))

    def on_enter(self, userdata):

        Logger.loginfo(
            f'MoveForward: {self._duration}s'
        )

        self._driven = 0.0
        self._last_time = None
        self._watch = OdomWatch(self._odom()[1], self._now())
        self._heading = None
        self._correction = None
        self._corrections = 0
        self._finished = False
        self._waiting = False

    def execute(self, userdata):

        if self._finished:
            return 'done'

        now = self._now()
        if self._last_time is not None:
            self._driven += now - self._last_time
            self._last_time = now

        braking = self._driven >= self._duration
        if braking and self._last_time is not None:
            # Stop now: on_exit only runs once the operator has approved the transition.
            self._stop()
            self._last_time = None

        if self._corrections > MAX_CORRECTIONS:
            return None

        odom, stamp = self._odom()
        if self._watch.is_new(stamp, now):
            self._waiting = False
            if braking:
                return self._correct(odom)
            self._last_time = now
            yaw = yaw_from_quaternion(odom.pose.pose.orientation)
            if self._heading is None:
                self._heading = yaw
            msg = Twist()
            msg.linear.x = self._speed
            msg.angular.z = hold_heading(self._heading, yaw)
            self._pub.publish('/cmd_vel', msg)
        elif self._watch.is_old(now):
            self._stop()
            self._last_time = None
            if not self._waiting:
                self._waiting = True
                Logger.logwarn('MoveForward: no new /odom data, the robot waits')

        return None

    def _correct(self, odom):

        if abs(odom.twist.twist.linear.x) > 0.01:
            return None

        yaw = yaw_from_quaternion(odom.pose.pose.orientation)
        if self._correction is None:
            self._correction = TurnControl(math.degrees(heading_error(self._heading, yaw)), 0.3)

        msg = Twist()
        msg.angular.z = self._correction.update(yaw, odom.twist.twist.angular.z)
        self._corrections += 1
        if self._corrections > MAX_CORRECTIONS:
            self._stop()
            Logger.logerr('MoveForward: stopped, the direction could not be corrected')
            return None

        self._pub.publish('/cmd_vel', msg)
        if self._correction.finished:
            self._finished = True
            return 'done'

        return None

    def on_exit(self, userdata):

        self._stop()

    def on_stop(self):

        self._stop()
        self._sub.unsubscribe_topic('/odom', inst_id=id(self))

    def on_pause(self):

        self._stop()
        if self._last_time is not None:
            self._driven += self._now() - self._last_time
            self._last_time = None

    def on_resume(self, userdata):

        # The paused time does not count, because driving starts with the next /odom message.
        self._watch = OdomWatch(self._odom()[1], self._now())

    def _now(self):

        return self._node.get_clock().now().nanoseconds * 1e-9

    def _odom(self):

        odom = self._sub.get_last_msg('/odom')
        if odom is None:
            return None, None
        return odom, (odom.header.stamp.sec, odom.header.stamp.nanosec)

    def _stop(self):

        self._pub.publish('/cmd_vel', Twist())
