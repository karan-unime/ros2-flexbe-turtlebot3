"""Test the turn against a simple robot model with limited acceleration."""

import math

from flexbe_behaviors.turn_control import hold_heading
from flexbe_behaviors.turn_control import TurnControl
import pytest


def simulate(angle, start=0.0, yaw_rate=0.0, acceleration=0.4, period=0.1):
    """Return the turned angle in degrees and the time in seconds."""
    turn, yaw, time = TurnControl(angle, 0.5), start, 0.0
    while not turn.finished:
        wrapped = math.atan2(math.sin(yaw), math.cos(yaw))
        command = turn.update(wrapped, yaw_rate)
        for _ in range(10):
            step = acceleration * period / 10
            change = max(-step, min(step, command - yaw_rate))
            yaw_rate += change
            yaw += yaw_rate * period / 10
        time += period
        assert time < 30
    return math.degrees(yaw - start), time


@pytest.mark.parametrize('angle', [90, -90, 57, 180, -200])
@pytest.mark.parametrize('start', [0.0, 3.0, -3.0])
def test_turns_by_the_angle(angle, start):
    turned, _ = simulate(angle, start)
    assert turned == pytest.approx(angle, abs=1.0)


@pytest.mark.parametrize('yaw_rate', [0.3, -0.3])
def test_corrects_a_rotation_at_the_start(yaw_rate):
    turned, _ = simulate(90, yaw_rate=yaw_rate)
    assert turned == pytest.approx(90, abs=1.0)


def test_hold_heading_takes_the_short_way():
    assert hold_heading(0.0, 0.1) == pytest.approx(-0.15)
    speed = hold_heading(math.radians(179), math.radians(-179))
    assert speed == pytest.approx(-1.5 * math.radians(2))
    assert hold_heading(0.0, 2.0) == -0.3
