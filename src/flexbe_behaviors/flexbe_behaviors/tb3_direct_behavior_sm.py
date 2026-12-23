#!/usr/bin/env python3
"""TB3Direct: simple forward-turn-turn-stop test behavior."""

from flexbe_core import Autonomy
from flexbe_core import Behavior
from flexbe_core import ConcurrencyContainer
from flexbe_core import Logger
from flexbe_core import OperatableStateMachine
from flexbe_core import PriorityContainer
from flexbe_behaviors.move_forward_state import MoveForwardState
from flexbe_behaviors.turn_left_state import TurnLeftState
from flexbe_behaviors.turn_right_state import TurnRightState
from flexbe_behaviors.stop_robot_state import StopRobotState
from flexbe_behaviors.log_message_state import LogMessageState


class TB3DirectBehaviorSM(Behavior):

    def __init__(self, node):
        super().__init__()
        self.name = 'TB3Direct'

        OperatableStateMachine.initialize_ros(node)
        ConcurrencyContainer.initialize_ros(node)
        PriorityContainer.initialize_ros(node)
        Logger.initialize(node)
        MoveForwardState.initialize_ros(node)
        TurnLeftState.initialize_ros(node)
        TurnRightState.initialize_ros(node)
        StopRobotState.initialize_ros(node)
        LogMessageState.initialize_ros(node)

    def create(self):

        _state_machine = OperatableStateMachine(outcomes=['finished'])

        with _state_machine:

            OperatableStateMachine.add(
                'LogStart',
                LogMessageState(message='TB3 Direct Start'),
                transitions={'done': 'MoveForward'},
                autonomy={'done': Autonomy.Off}
            )

            OperatableStateMachine.add(
                'MoveForward',
                MoveForwardState(speed=0.2, duration=3.0),
                transitions={'done': 'TurnLeft'},
                autonomy={'done': Autonomy.Low}
            )

            OperatableStateMachine.add(
                'TurnLeft',
                TurnLeftState(duration=2.0),
                transitions={'done': 'TurnRight'},
                autonomy={'done': Autonomy.Off}
            )

            OperatableStateMachine.add(
                'TurnRight',
                TurnRightState(duration=2.0),
                transitions={'done': 'StopRobot'},
                autonomy={'done': Autonomy.Off}
            )

            OperatableStateMachine.add(
                'StopRobot',
                StopRobotState(),
                transitions={'done': 'finished'},
                autonomy={'done': Autonomy.Off}
            )

        return _state_machine
