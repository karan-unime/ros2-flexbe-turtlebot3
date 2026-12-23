#!/usr/bin/env python3
"""Turn by a measured angle, or keep a heading. Heading in, turning speed out. No ROS in here."""

import math

TOLERANCE = math.radians(0.15)
STANDING = 0.02  # rad/s, slower than this counts as standing still
SLOW_DOWN = 0.7  # 1/s, turning speed per rad that is left
MIN_SPEED = 0.03  # rad/s
HOLD = 1.5  # 1/s, turning speed per rad away from the heading to keep
MAX_HOLD_SPEED = 0.3  # rad/s


def yaw_from_quaternion(q):
    """Return the heading in rad."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def heading_error(target, yaw):
    """Return the angle in rad from the heading to the target, on the short way."""
    return math.atan2(math.sin(target - yaw), math.cos(target - yaw))


def hold_heading(target, yaw):
    """Return the turning speed that brings the robot back to the target heading."""
    return max(-MAX_HOLD_SPEED, min(MAX_HOLD_SPEED, HOLD * heading_error(target, yaw)))


class OdomWatch:
    """Tell new position data from old data. Times are in seconds."""

    def __init__(self, stamp, now, limit=0.5):
        # The message that is already there may be old, so wait for the next one.
        self._stamp = stamp
        self._changed = now
        self._limit = limit

    def is_new(self, stamp, now):
        """Return True once for every new message."""
        if stamp is None or stamp == self._stamp:
            return False
        self._stamp = stamp
        self._changed = now
        return True

    def is_old(self, now):
        """Return True if no new message came for too long."""
        return now - self._changed > self._limit


class TurnControl:
    """Follow one turn. A positive angle (in degrees) is a left turn."""

    def __init__(self, angle, speed):
        self._left = math.radians(angle)
        self._speed = abs(speed)
        self._last_yaw = None
        self.finished = False

    @property
    def remaining(self):
        """Return the angle in degrees that is still left."""
        return math.degrees(self._left)

    def update(self, yaw, yaw_rate):
        """Take the measured heading and return the turning speed to command."""
        if self._last_yaw is not None:
            # Add up small steps, so passing from +180 to -180 degrees is no problem.
            self._left -= heading_error(yaw, self._last_yaw)
        self._last_yaw = yaw

        if abs(self._left) <= TOLERANCE:
            self.finished = abs(yaw_rate) < STANDING
            return 0.0
        speed = min(self._speed, max(MIN_SPEED, SLOW_DOWN * abs(self._left)))
        return math.copysign(speed, self._left)
