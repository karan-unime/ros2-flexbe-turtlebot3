"""Tests for the cliff-walking grid, the two learning rules and the logged traces."""

import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import rl_traces as rl  # noqa: E402

NORTH, EAST, SOUTH, WEST = range(4)


@pytest.mark.parametrize('state, action, expected', [
    ((3, 0), NORTH, ((2, 0), -1, 'move')),
    ((3, 0), EAST, ((3, 0), -100, 'fall')),
    ((3, 0), WEST, ((3, 0), -1, 'bump')),
    ((3, 0), SOUTH, ((3, 0), -1, 'bump')),
    ((2, 1), SOUTH, ((3, 0), -100, 'fall')),
    ((2, 10), SOUTH, ((3, 0), -100, 'fall')),
    ((2, 11), SOUTH, ((3, 11), -1, 'goal')),
    ((0, 5), NORTH, ((0, 5), -1, 'bump')),
    ((1, 11), EAST, ((1, 11), -1, 'bump')),
])
def test_step(state, action, expected):
    assert rl.step(state, action) == expected


def test_grid_has_ten_cliff_cells():
    assert sum(rl.is_cliff((r, c)) for r in range(rl.ROWS) for c in range(rl.COLS)) == 10


def test_shortest_route_has_13_steps():
    seen, frontier, distance = {rl.START}, [rl.START], 0
    while rl.GOAL not in frontier:
        moves = [rl.step(s, a) for s in frontier for a in range(4)]
        frontier = list({n for n, _, event in moves if event != 'fall'} - seen)
        seen.update(frontier)
        distance += 1
    assert distance == 13


def test_learning_targets_differ():
    q = rl.new_q()
    q[(2, 1)] = [-5.0, -2.0, -50.0, -7.0]
    assert rl.target('q_learning', q, -1, (2, 1), SOUTH) == -3.0
    assert rl.target('sarsa', q, -1, (2, 1), SOUTH) == -51.0
    assert rl.target('q_learning', q, -1, rl.GOAL, None) == -1
    assert rl.target('sarsa', q, -1, rl.GOAL, None) == -1


def test_epsilon_greedy_rate():
    q, rng = rl.new_q(), random.Random(1)
    q[rl.START] = [0.0, -1.0, -1.0, -1.0]
    picks = [rl.choose(q, rl.START, rng, 0.1) for _ in range(40000)]
    # Best action: 0.9 by greed plus 0.1 / 4 by chance.
    assert picks.count(NORTH) / len(picks) == pytest.approx(0.925, abs=0.006)


@pytest.mark.parametrize('algorithm', rl.ALGORITHMS)
def test_logged_steps_replay_on_the_grid(algorithm):
    q, rng = rl.new_q(), random.Random(3)
    for _ in range(50):
        steps = rl.run_episode(q, rng, algorithm)
        assert steps[0][0] == rl.START and steps[-1][3] == rl.GOAL
        for state, action, reward, nxt, event, _ in steps:
            assert rl.step(state, action) == (nxt, reward, event)
        assert all(a[3] == b[0] for a, b in zip(steps, steps[1:]))


@pytest.mark.parametrize('algorithm', rl.ALGORITHMS)
def test_q_table_equals_replay_of_the_log(algorithm):
    """Relearn the Q-table from the log only; this catches a wrong update order."""
    q, rng = rl.new_q(), random.Random(5)
    replay = rl.new_q()
    for _ in range(50):
        steps = rl.run_episode(q, rng, algorithm)
        for i, (state, action, reward, nxt, _, _) in enumerate(steps):
            if nxt == rl.GOAL:
                future = 0.0
            elif algorithm == 'q_learning':
                future = max(replay[nxt])
            else:
                future = replay[nxt][steps[i + 1][1]]
            replay[state][action] += 0.1 * (reward + future - replay[state][action])
    for state in q:
        assert replay[state] == pytest.approx(q[state])


def test_trained_episodes_do_not_learn():
    q, rng = rl.new_q(), random.Random(7)
    rl.run_episode(q, rng, 'sarsa')
    before = {s: list(v) for s, v in q.items()}
    rl.run_episode(q, rng)
    assert q == before


def test_same_seed_gives_same_run(monkeypatch):
    monkeypatch.setattr(rl, 'TRAIN_EPISODES', 60)
    monkeypatch.setattr(rl, 'TRAINED_EPISODES', 20)
    assert rl.run('sarsa', 2) == rl.run('sarsa', 2)
    assert rl.run('sarsa', 2) != rl.run('sarsa', 3)
