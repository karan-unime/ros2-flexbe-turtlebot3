#!/usr/bin/env python3

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyPublisher
from flexbe_core.proxy import ProxySubscriberCached
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from flexbe_behaviors.turn_control import OdomWatch
from flexbe_behaviors.turn_control import TurnControl
from flexbe_behaviors.turn_control import yaw_from_quaternion


class TurnRightState(EventState):
    """
    Turns TurtleBot3 right by an angle that is measured with /odom.

    Without new /odom data the robot stands still. After the timeout it stays
    stopped and the state does not return done: the operator has to decide.

    -- angle    float  Degrees to turn
    -- speed    float  Highest turning speed in rad/s
    -- timeout  float  Longest time for the turn in seconds, without pauses

    <= done
    """

    def __init__(self, angle=90.0, speed=0.5, timeout=30.0):
        super(TurnRightState, self).__init__(
            outcomes=['done']
        )

        self._angle = angle
        self._speed = speed
        self._timeout = timeout
        self._turn = None
        self._watch = None
        self._started = None
        self._paused = None
        self._finished = False
        self._failed = False
        self._waiting = False

        self._pub = ProxyPublisher({
            '/cmd_vel': Twist
        })
        self._sub = ProxySubscriberCached({'/odom': Odometry}, inst_id=id(self))

    def on_enter(self, userdata):

        Logger.loginfo(
            f'TurnRight: {self._angle} degrees'
        )

        self._turn = TurnControl(-self._angle, self._speed)
        self._started = self._now()
        self._watch = OdomWatch(self._odom()[1], self._started)
        self._finished = False
        self._failed = False
        self._waiting = False

    def execute(self, userdata):

        if self._finished:
            return 'done'

        if self._failed:
            return None

        now = self._now()
        if now - self._started > self._timeout:
            self._stop()
            self._failed = True
            Logger.logerr(
                f'TurnRight: stopped after {self._timeout} s, '
                f'{abs(self._turn.remaining):.1f} degrees are missing')
            return None

        odom, stamp = self._odom()
        if self._watch.is_new(stamp, now):
            self._waiting = False
            msg = Twist()
            msg.angular.z = self._turn.update(
                yaw_from_quaternion(odom.pose.pose.orientation), odom.twist.twist.angular.z)
            self._pub.publish('/cmd_vel', msg)
            if self._turn.finished:
                self._finished = True
                return 'done'
        elif self._watch.is_old(now):
            self._stop()
            if not self._waiting:
                self._waiting = True
                Logger.logwarn('TurnRight: no new /odom data, the robot waits')

        return None

    def on_exit(self, userdata):

        self._stop()

    def on_stop(self):

        self._stop()
        self._sub.unsubscribe_topic('/odom', inst_id=id(self))

    def on_pause(self):

        self._stop()
        self._paused = self._now()

    def on_resume(self, userdata):

        # The angle goes on from the measured heading. Do not count the paused time.
        now = self._now()
        self._started = min(now, self._started + now - self._paused)
        self._watch = OdomWatch(self._odom()[1], now)

    def _now(self):

        return self._node.get_clock().now().nanoseconds * 1e-9

    def _odom(self):

        odom = self._sub.get_last_msg('/odom')
        if odom is None:
            return None, None
        return odom, (odom.header.stamp.sec, odom.header.stamp.nanosec)

    def _stop(self):

        self._pub.publish('/cmd_vel', Twist())
