#!/usr/bin/env python3
"""SquarePatrol: robot drives a square, operator confirms each forward move."""

from flexbe_core import Autonomy
from flexbe_core import Behavior
from flexbe_core import ConcurrencyContainer
from flexbe_core import Logger
from flexbe_core import OperatableStateMachine
from flexbe_core import PriorityContainer
from flexbe_behaviors.move_forward_state import MoveForwardState
from flexbe_behaviors.turn_left_state import TurnLeftState
from flexbe_behaviors.stop_robot_state import StopRobotState
from flexbe_behaviors.log_message_state import LogMessageState


class SquarePatrolBehaviorSM(Behavior):

    def __init__(self, node):
        super().__init__()
        self.name = 'SquarePatrol'

        OperatableStateMachine.initialize_ros(node)
        ConcurrencyContainer.initialize_ros(node)
        PriorityContainer.initialize_ros(node)
        Logger.initialize(node)
        MoveForwardState.initialize_ros(node)
        TurnLeftState.initialize_ros(node)
        StopRobotState.initialize_ros(node)
        LogMessageState.initialize_ros(node)

    def create(self):

        _state_machine = OperatableStateMachine(outcomes=['finished'])

        with _state_machine:

            OperatableStateMachine.add(
                'LogStart',
                LogMessageState(message='Square Patrol Start'),
                transitions={'done': 'Forward1'},
                autonomy={'done': Autonomy.Off}
            )

            OperatableStateMachine.add(
                'Forward1',
                MoveForwardState(speed=0.2, duration=3.0),
                transitions={'done': 'Turn1'},
                autonomy={'done': Autonomy.Low}
            )

            OperatableStateMachine.add(
                'Turn1',
                TurnLeftState(duration=3.14),
                transitions={'done': 'Forward2'},
                autonomy={'done': Autonomy.Off}
            )

            OperatableStateMachine.add(
                'Forward2',
                MoveForwardState(speed=0.2, duration=3.0),
                transitions={'done': 'Turn2'},
                autonomy={'done': Autonomy.Low}
            )

            OperatableStateMachine.add(
                'Turn2',
                TurnLeftState(duration=3.14),
                transitions={'done': 'Forward3'},
                autonomy={'done': Autonomy.Off}
            )

            OperatableStateMachine.add(
                'Forward3',
                MoveForwardState(speed=0.2, duration=3.0),
                transitions={'done': 'Turn3'},
                autonomy={'done': Autonomy.Off}
            )

            OperatableStateMachine.add(
                'Turn3',
                TurnLeftState(duration=3.14),
                transitions={'done': 'Forward4'},
                autonomy={'done': Autonomy.Off}
            )

            OperatableStateMachine.add(
                'Forward4',
                MoveForwardState(speed=0.2, duration=3.0),
                transitions={'done': 'Turn4'},
                autonomy={'done': Autonomy.Low}
            )

            OperatableStateMachine.add(
                'Turn4',
                TurnLeftState(duration=3.14),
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
