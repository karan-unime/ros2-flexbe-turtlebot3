"""Run the real state code with a simulated clock, robot and /odom, without ROS communication."""

import math
from types import SimpleNamespace

from flexbe_behaviors import move_forward_state, turn_left_state, turn_right_state
from flexbe_core.core.ros_state import RosState
from flexbe_core.state_logger import StateLogger
from nav_msgs.msg import Odometry
import pytest

MODULES = {'left': (turn_left_state, 'TurnLeftState'),
           'right': (turn_right_state, 'TurnRightState'),
           'forward': (move_forward_state, 'MoveForwardState')}


class World:
    """A robot with limited turning acceleration that follows /cmd_vel."""

    def __init__(self, yaw=0.0):
        self.time, self.yaw, self.rate, self.x = 0.0, yaw, 0.0, 0.0
        self.turned = 0.0
        self.command = (0.0, 0.0)
        self.odom_works = True
        self.odom = None
        self.warnings, self.errors = [], []

    # The parts of the ROS node, publisher and subscriber that the states use.
    def get_clock(self):
        return self

    def now(self):
        return SimpleNamespace(nanoseconds=int(self.time * 1e9))

    def publish(self, _, msg):
        self.command = (msg.linear.x, msg.angular.z)

    def get_last_msg(self, _):
        return self.odom

    def unsubscribe_topic(self, *_, **__):
        pass

    def step(self, seconds=0.1):
        """Move the robot on and send /odom if it works."""
        for _ in range(round(seconds * 100)):
            self.rate += max(-0.004, min(0.004, self.command[1] - self.rate))
            self.yaw += self.rate * 0.01
            self.turned += self.rate * 0.01
            self.x += self.command[0] * 0.01
            self.time += 0.01
        if self.odom_works:
            self.odom = Odometry()
            self.odom.header.stamp.sec = int(self.time)
            self.odom.header.stamp.nanosec = int(self.time % 1 * 1e9)
            self.odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
            self.odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
            self.odom.twist.twist.angular.z = self.rate
            self.odom.twist.twist.linear.x = self.command[0]


@pytest.fixture
def make(monkeypatch):
    """Return a function that creates a state in a world and enters it."""
    def create(kind, world, **parameters):
        module, name = MODULES[kind]
        monkeypatch.setattr(RosState, '_node', world)
        monkeypatch.setattr(StateLogger, '_node', world)
        monkeypatch.setattr(module, 'ProxyPublisher', lambda *_, **__: world)
        monkeypatch.setattr(module, 'ProxySubscriberCached', lambda *_, **__: world)
        monkeypatch.setattr(module, 'Logger', SimpleNamespace(
            loginfo=lambda _: None, logwarn=world.warnings.append, logerr=world.errors.append))
        state = getattr(module, name)(**parameters)
        state.on_enter(None)
        return state
    return create


def execute(state):
    """Call the code of the state itself, without the FlexBE wrappers around it."""
    return type(state).execute(state, None)


def run(state, world, seconds):
    """Execute until done or until the time is over; return the outcome."""
    for _ in range(round(seconds * 10)):
        if execute(state) == 'done':
            return 'done'
        world.step()
    return None


@pytest.mark.parametrize('kind, sign', [('left', 1), ('right', -1)])
@pytest.mark.parametrize('start', [0.0, 3.1, -3.1])
def test_turns_90_and_stands_still(make, kind, sign, start):
    world = World(start)
    world.step()
    assert run(make(kind, world), world, 20) == 'done'
    assert math.degrees(world.turned) == pytest.approx(sign * 90, abs=1)
    assert abs(world.rate) < 0.03 and world.command == (0.0, 0.0)


@pytest.mark.parametrize('kind', MODULES)
def test_no_movement_while_waiting_for_approval(make, kind):
    world = World()
    world.step()
    state = make(kind, world)
    assert run(state, world, 20) == 'done'
    world.step(1)
    place = world.yaw, world.x
    for _ in range(50):
        assert execute(state) == 'done'
        world.step()
        assert world.command == (0.0, 0.0)
    assert (world.yaw, world.x) == pytest.approx(place, abs=1e-3)


@pytest.mark.parametrize('kind', MODULES)
def test_never_drives_without_odom(make, kind):
    world = World()
    world.odom_works = False
    state = make(kind, world)
    for _ in range(20):
        assert execute(state) is None
        assert world.command == (0.0, 0.0)
        world.step()
    assert len(world.warnings) == 1


@pytest.mark.parametrize('kind', MODULES)
def test_never_starts_with_an_old_message(make, kind):
    world = World()
    world.step()
    world.odom_works = False
    state = make(kind, world)
    for _ in range(20):
        assert execute(state) is None
        assert world.command == (0.0, 0.0)
        world.step()


@pytest.mark.parametrize('kind', MODULES)
def test_stops_when_odom_stops_and_goes_on_after(make, kind):
    world = World()
    world.step()
    state = make(kind, world)
    assert run(state, world, 1.5) is None
    assert world.command != (0.0, 0.0)
    world.odom_works = False
    assert run(state, world, 0.8) is None
    assert world.command == (0.0, 0.0)
    assert run(state, world, 3) is None
    world.odom_works = True
    world.step()
    assert run(state, world, 20) == 'done'
    if kind != 'forward':
        assert abs(math.degrees(world.turned)) == pytest.approx(90, abs=1)


@pytest.mark.parametrize('kind', MODULES)
def test_pause_stops_and_resume_goes_on(make, kind):
    world = World()
    world.step()
    state = make(kind, world, **({} if kind == 'forward' else {'timeout': 10.0}))
    assert run(state, world, 1.5) is None
    state.on_pause()
    assert world.command == (0.0, 0.0)
    world.step(20)
    state.on_resume(None)
    assert run(state, world, 20) == 'done'
    assert not world.errors
    if kind == 'forward':
        assert world.x == pytest.approx(0.6, abs=0.03)
    else:
        assert abs(math.degrees(world.turned)) == pytest.approx(90, abs=1)


@pytest.mark.parametrize('kind', ['left', 'right'])
def test_timeout_stops_and_never_says_done(make, kind):
    world = World()
    world.step()
    state = make(kind, world, timeout=2.0)
    assert run(state, world, 10) is None
    assert world.command == (0.0, 0.0) and abs(world.rate) < 0.03
    assert len(world.errors) == 1


def test_forward_corrects_a_rotation_at_the_start(make):
    world = World()
    world.step()
    world.rate = 0.2
    state = make('forward', world)
    assert run(state, world, 10) == 'done'
    # The robot rotates already, so its heading is the one of the first new /odom message.
    assert abs(math.degrees(world.yaw - state._heading)) < 0.3
    assert world.x == pytest.approx(0.6, abs=0.03)


@pytest.mark.parametrize('kind', MODULES)
def test_pause_just_before_the_start(make, kind):
    """Here FlexBE calls on_pause, on_enter and on_resume in this order."""
    world = World()
    world.step()
    state = make(kind, world)
    state.on_pause()
    world.step(5)
    state.on_enter(None)
    state.on_resume(None)
    assert run(state, world, 20) == 'done'


def test_forward_corrects_a_twist_from_braking(make):
    world = World()
    world.step()
    state = make('forward', world)
    while world.command[0] or not world.x:
        assert execute(state) is None
        world.step()
    world.yaw -= math.radians(1.5)
    world.step()
    assert run(state, world, 10) == 'done'
    assert abs(math.degrees(world.yaw)) < 0.3 and world.command == (0.0, 0.0)


def test_forward_gives_up_if_it_cannot_correct(make):
    world = World()
    world.step()
    state = make('forward', world)
    while world.command[0] or not world.x:
        execute(state)
        world.step()
    for _ in range(150):
        world.yaw = 0.2
        world.rate = 0.0
        world.step(0.01)
        assert execute(state) is None
    assert len(world.errors) == 1 and world.command == (0.0, 0.0)
