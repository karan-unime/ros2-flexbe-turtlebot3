#!/usr/bin/env python3
"""OperatorDecision: robot moves then waits for operator to choose direction."""

from flexbe_core import Autonomy
from flexbe_core import Behavior
from flexbe_core import OperatableStateMachine
from flexbe_core import initialize_flexbe_core
from flexbe_behaviors.move_forward_state import MoveForwardState
from flexbe_behaviors.turn_left_state import TurnLeftState
from flexbe_behaviors.turn_right_state import TurnRightState
from flexbe_behaviors.stop_robot_state import StopRobotState


class OperatorDecisionBehaviorSM(Behavior):

    def __init__(self, node):
        super().__init__()
        self.name = 'OperatorDecision'

        initialize_flexbe_core(node)

    def create(self):

        _state_machine = OperatableStateMachine(outcomes=['finished'])

        with _state_machine:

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
                autonomy={'done': Autonomy.Low}
            )

            OperatableStateMachine.add(
                'TurnRight',
                TurnRightState(duration=2.0),
                transitions={'done': 'StopRobot'},
                autonomy={'done': Autonomy.Low}
            )

            OperatableStateMachine.add(
                'StopRobot',
                StopRobotState(),
                transitions={'done': 'finished'},
                autonomy={'done': Autonomy.Off}
            )

        return _state_machine
