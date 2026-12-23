#!/usr/bin/env python3
"""
Run SquarePatrol several times and approve its transitions automatically.

Usage: python3 run_patrols.py low high low ... [--out runs.csv]

Needs Gazebo and FlexBE (started with log_enabled:=True). FlexBE writes the logs.
There is no human operator: at Low autonomy this script sends every approval, and
only after the robot stood still for STILL_SECONDS. Waiting times in the logs
therefore show this script, not a person.

The script stops at the first problem. If the robot still moves then, it stops
the behavior too.
"""

import argparse
import csv
import math
import sys
import time
import zlib
from pathlib import Path

import rclpy
from flexbe_msgs.msg import BehaviorRequest, BehaviorSync, BEStatus, CommandFeedback, Container, OutcomeRequest
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Empty

STILL_SECONDS = 5.0
LEVELS = {'low': 1, 'high': 2}
# Name, next state, required autonomy: the same as in square_patrol_behavior_sm.py.
STATES = [('LogStart', 'Forward1', 0), ('Forward1', 'Turn1', 1), ('Turn1', 'Forward2', 0),
          ('Forward2', 'Turn2', 1), ('Turn2', 'Forward3', 0), ('Forward3', 'Turn3', 1),
          ('Turn3', 'Forward4', 0), ('Forward4', 'Turn4', 1), ('Turn4', 'StopRobot', 0),
          ('StopRobot', 'finished', 0)]
APPROVE = [name for name, _, level in STATES if level == 1]


class Problem(Exception):
    pass


def state_id(path):
    return zlib.adler32(path.encode()) & 0x7FFFFF00


def wrap(angle):
    return (angle + 180) % 360 - 180


class Runner(Node):
    def __init__(self):
        super().__init__('patrol_runner')
        self.pose = self.heartbeat = self.end = None
        self.pose_time = 0.0
        self.requests, self.feedback, self.commands = [], [], []
        self.start = self.create_publisher(BehaviorRequest, '/flexbe/request_behavior', 10)
        self.approve = self.create_publisher(OutcomeRequest, '/flexbe/command/transition', 10)
        self.preempt = self.create_publisher(Empty, '/flexbe/command/preempt', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(Twist, '/cmd_vel', lambda m: self.commands.append((m.linear.x, m.angular.z)), 50)
        self.create_subscription(BehaviorSync, '/flexbe/heartbeat', self.on_heartbeat, 10)
        self.create_subscription(OutcomeRequest, '/flexbe/outcome_request', self.on_request, 10)
        self.create_subscription(CommandFeedback, '/flexbe/command_feedback', self.feedback.append, 10)
        self.create_subscription(BEStatus, '/flexbe/status', self.on_status, 10)

    def on_odom(self, m):
        q, p = m.pose.pose.orientation, m.pose.pose.position
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        self.pose, self.pose_time = (p.x, p.y, yaw), time.time()

    def on_heartbeat(self, m):
        self.heartbeat = m

    def on_request(self, m):
        if m.outcome != 255:  # 255 takes an earlier request back
            self.requests.append(m.target)

    def on_status(self, m):
        if m.code in (BEStatus.FINISHED, BEStatus.FAILED, BEStatus.ERROR):
            self.end = m.code

    def distance(self, start):
        return math.hypot(self.pose[0] - start[0], self.pose[1] - start[1])

    def wait(self, seconds, until=lambda: False, start=None):
        """Spin until the condition is true; return False if the time is over."""
        limit = time.time() + seconds
        while not until():
            if time.time() > limit:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
            if start:
                self.check_odom()
                if self.distance(start) > 1.2:
                    raise Problem('ROBOT MOVED: it is more than 1.2 m from its start')
        return True

    def check_odom(self):
        """Raise Problem if the position data stopped, because then nobody can tell what the robot does."""
        if time.time() - self.pose_time > 1.0:
            raise Problem('NO ODOM DATA: is Gazebo still running?')

    def check_still(self, seconds, when):
        """Raise Problem if the robot moves, gets a drive command, or sends no position data."""
        self.commands.clear()
        first, limit = self.pose, time.time() + seconds
        while time.time() < limit:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.check_odom()
            moved, turned = self.distance(first), abs(wrap(self.pose[2] - first[2]))
            if moved > 0.005 or turned > 0.5:
                raise Problem(f'ROBOT MOVED: {moved:.3f} m and {turned:.1f} degrees {when}')
        if any(c != (0.0, 0.0) for c in self.commands):
            raise Problem(f'DRIVE COMMAND: the robot got one {when}')

    def engine_listens(self):
        infos = self.get_subscriptions_info_by_topic('/flexbe/command/transition')
        return any(i.node_name == 'behavior' for i in infos) and self.approve.get_subscription_count() > 0

    def run(self, level):
        """Do one run and return its measurements."""
        self.heartbeat = None
        if not self.wait(12, lambda: self.pose and self.heartbeat and self.start.get_subscription_count() > 0):
            raise Problem('no odometry, no heartbeat or no behavior launcher')
        if self.heartbeat.behavior_id != 0:
            raise Problem('another behavior is active')
        self.check_still(2, 'before the start')

        root = Container(state_id=state_id(''), type=1, path='', children=[s[0] for s in STATES], outcomes=['finished'])
        children = [Container(state_id=state_id('/' + name), type=0, path='/' + name, outcomes=['done'],
                              transitions=[target], autonomy=[need]) for name, target, need in STATES]
        self.end = None
        self.requests.clear()
        start, began = self.pose, time.time()
        self.start.publish(BehaviorRequest(behavior_name='flexbe_behaviors/SquarePatrol',
                                           autonomy_level=LEVELS[level], structure=[root] + children))
        if level == 'low':
            for name in APPROVE:
                self.approve_state(name, start)
        if not self.wait(90, lambda: self.end is not None, start):
            raise Problem('the behavior did not finish in time')
        if self.end != BEStatus.FINISHED:
            raise Problem(f'the behavior ended with status {self.end}')
        if level == 'high' and self.requests:
            raise Problem('the behavior asked for approval at High autonomy')
        took = time.time() - began
        self.wait(1)
        self.check_still(2, 'after the end')
        return {'level': level, 'started': f'{began:.3f}', 'seconds': f'{took:.2f}',
                'approvals': len(APPROVE) if level == 'low' else 0,
                'start_to_end_m': f'{self.distance(start):.3f}',
                'direction_error_deg': f'{wrap(self.pose[2] - start[2]):.2f}'}

    def approve_state(self, name, start):
        target = state_id('/' + name)
        self.wait(30, lambda: target in self.requests or self.end is not None, start)
        if target not in self.requests or self.end is not None:
            raise Problem(f'{name} did not ask for approval')
        self.wait(0.5)
        self.heartbeat = None
        self.check_still(STILL_SECONDS, f'before the approval of {name}')
        active = self.heartbeat and self.heartbeat.current_state_checksums
        if not active or active[-1] & 0x7FFFFF00 != target:
            raise Problem(f'{name} is not the active state')
        if not self.engine_listens():
            raise Problem('the behavior engine does not listen for approvals')
        self.feedback.clear()
        self.approve.publish(OutcomeRequest(outcome=0, target=target))
        if not self.wait(3, lambda: self.feedback):
            raise Problem(f'the engine did not accept the approval of {name}')


def make_safe(runner):
    """Stop the behavior unless the robot surely stands still, and report what is known."""
    try:
        runner.check_still(2, 'after the problem')
        print('The robot stands still; the behavior was left as it is', flush=True)
        return
    except Problem as problem:
        print(f'Stopping the behavior: {problem}', flush=True)
    runner.preempt.publish(Empty())
    runner.wait(3)
    try:
        runner.check_still(2, 'after the stop command')
        print('The robot stands still now', flush=True)
    except Problem as problem:
        print(f'Not sure that the robot stands still: {problem}', flush=True)


def main():
    parser = argparse.ArgumentParser(description='Run SquarePatrol and approve it automatically.')
    parser.add_argument('levels', nargs='+', choices=LEVELS)
    parser.add_argument('--out', type=Path, default=Path(__file__).parent / 'data' / 'robot' / 'runs.csv')
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    runner = Runner()
    for i, level in enumerate(args.levels, 1):
        try:
            row = runner.run(level)
        except Problem as problem:
            print(f'STOP in run {i} ({level}): {problem}', flush=True)
            if runner.pose:
                make_safe(runner)
            sys.exit(1)
        new = not args.out.exists()
        with open(args.out, 'a', newline='') as f:
            writer = csv.DictWriter(f, row.keys())
            if new:
                writer.writeheader()
            writer.writerow(row)
        print(f'run {i}/{len(args.levels)}: {row}', flush=True)


if __name__ == '__main__':
    main()
