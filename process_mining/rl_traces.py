#!/usr/bin/env python3
"""
Train Q-learning and SARSA on the 4x12 cliff-walking grid and log their traces.

Usage: python3 rl_traces.py [--out data]

Files written:
  traces_early.csv    every step of the first EARLY_EPISODES training episodes
  traces_trained.csv  every step of TRAINED_EPISODES episodes after training
  training.csv        one line per training episode (steps, return, falls)
  policies.json       greedy route and greedy action per cell, for every run
  summary.csv         one line per run (algorithm and seed)

"Trained" episodes use the final Q-table without learning, but still with
epsilon-greedy actions. A greedy policy would repeat one identical route.
"""

import argparse
import csv
import json
import random
from pathlib import Path
from statistics import mean, stdev

ROWS, COLS = 4, 12
START, GOAL = (3, 0), (3, 11)
ACTIONS = ('MoveNorth', 'MoveEast', 'MoveSouth', 'MoveWest')
DELTAS = ((-1, 0), (0, 1), (1, 0), (0, -1))

ALPHA, GAMMA, EPSILON = 0.1, 1.0, 0.1
TRAIN_EPISODES, EARLY_EPISODES, TRAINED_EPISODES = 3000, 100, 500
SEEDS = range(10)
ALGORITHMS = ('q_learning', 'sarsa')
MAX_STEPS = 10000  # Safety limit; a run that reaches it is reported, not hidden.

TRACE_FIELDS = ('algorithm', 'seed', 'phase', 'episode', 'step', 'row', 'col', 'action',
                'reward', 'next_row', 'next_col', 'event', 'greedy')


def is_cliff(cell):
    return cell[0] == ROWS - 1 and 0 < cell[1] < COLS - 1


def step(state, action):
    """Return (next_state, reward, event); event is move, bump, fall or goal."""
    row = min(max(state[0] + DELTAS[action][0], 0), ROWS - 1)
    col = min(max(state[1] + DELTAS[action][1], 0), COLS - 1)
    cell = (row, col)
    if is_cliff(cell):
        return START, -100, 'fall'
    if cell == GOAL:
        return cell, -1, 'goal'
    return cell, -1, 'bump' if cell == state else 'move'


def new_q():
    return {(r, c): [0.0] * 4 for r in range(ROWS) for c in range(COLS)}


def choose(q, state, rng, epsilon):
    """Epsilon-greedy action; equal best values are chosen between at random."""
    if rng.random() < epsilon:
        return rng.randrange(4)
    best = max(q[state])
    return rng.choice([a for a in range(4) if q[state][a] == best])


def target(algorithm, q, reward, next_state, next_action):
    """Return the learning target for one step."""
    if next_state == GOAL:
        return reward
    if algorithm == 'q_learning':
        return reward + GAMMA * max(q[next_state])
    return reward + GAMMA * q[next_state][next_action]


def run_episode(q, rng, algorithm=None, epsilon=EPSILON, max_steps=MAX_STEPS):
    """Run one episode and return its steps. It learns only if algorithm is given."""
    steps, state = [], START
    action = choose(q, state, rng, epsilon)
    while state != GOAL and len(steps) < max_steps:
        greedy = int(q[state][action] == max(q[state]))
        next_state, reward, event = step(state, action)
        # SARSA must learn from the action it will really take next.
        next_action = None
        if next_state != GOAL and algorithm != 'q_learning':
            next_action = choose(q, next_state, rng, epsilon)
        if algorithm:
            goal = target(algorithm, q, reward, next_state, next_action)
            q[state][action] += ALPHA * (goal - q[state][action])
        # Q-learning chooses after its update.
        if next_state != GOAL and algorithm == 'q_learning':
            next_action = choose(q, next_state, rng, epsilon)
        steps.append((state, action, reward, next_state, event, greedy))
        state, action = next_state, next_action
    return steps


def greedy_route(q):
    """Return (cells, reached_goal) for the greedy policy; stops when it loops."""
    cells, state = [START], START
    while state != GOAL:
        state = step(state, q[state].index(max(q[state])))[0]
        if state in cells:
            return cells + [state], False
        cells.append(state)
    return cells, True


def falls(steps):
    return sum(s[4] == 'fall' for s in steps)


def trace_rows(algorithm, seed, phase, episode, steps):
    for i, (state, action, reward, nxt, event, greedy) in enumerate(steps):
        yield (algorithm, seed, phase, episode, i, *state, ACTIONS[action], reward, *nxt, event, greedy)


def run(algorithm, seed):
    """Train one agent, then record its trained behaviour."""
    q, rng = new_q(), random.Random(f'{algorithm}-{seed}-train')
    early, training, truncated = [], [], 0
    for episode in range(TRAIN_EPISODES):
        steps = run_episode(q, rng, algorithm)
        truncated += steps[-1][3] != GOAL
        training.append((algorithm, seed, episode, len(steps), sum(s[2] for s in steps), falls(steps)))
        if episode < EARLY_EPISODES:
            early.extend(trace_rows(algorithm, seed, 'early', episode, steps))

    rng, trained, episodes = random.Random(f'{algorithm}-{seed}-trained'), [], []
    for episode in range(TRAINED_EPISODES):
        steps = run_episode(q, rng)
        truncated += steps[-1][3] != GOAL
        episodes.append(steps)
        trained.extend(trace_rows(algorithm, seed, 'trained', episode, steps))

    route, reached = greedy_route(q)
    last = training[-TRAINED_EPISODES:]
    summary = {
        'algorithm': algorithm, 'seed': seed,
        'greedy_reaches_goal': int(reached), 'greedy_steps': len(route) - 1,
        'greedy_edge_cells': sum(r == ROWS - 2 and 0 < c < COLS - 1 for r, c in route),
        'early_return': mean(t[4] for t in training[:EARLY_EPISODES]),
        'early_falls': sum(t[5] for t in training[:EARLY_EPISODES]) / EARLY_EPISODES,
        'late_training_return': mean(t[4] for t in last),
        'late_training_falls': sum(t[5] for t in last) / len(last),
        'trained_return': mean(sum(s[2] for s in e) for e in episodes),
        'trained_falls': sum(falls(e) for e in episodes) / len(episodes),
        'trained_steps': mean(len(e) for e in episodes),
        'truncated_episodes': truncated,
    }
    policy = {'algorithm': algorithm, 'seed': seed, 'route': route, 'reaches_goal': reached,
              'greedy_actions': {f'{r},{c}': ACTIONS[v.index(max(v))] for (r, c), v in q.items()
                                 if not is_cliff((r, c)) and (r, c) != GOAL}}
    return early, trained, training, policy, summary


def write_csv(path, header, rows):
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description='Create the cliff-walking traces.')
    parser.add_argument('--out', type=Path, default=Path(__file__).parent / 'data')
    out = parser.parse_args().out
    out.mkdir(parents=True, exist_ok=True)

    early, trained, training, policies, summaries = [], [], [], [], []
    for algorithm in ALGORITHMS:
        for seed in SEEDS:
            e, t, tr, policy, summary = run(algorithm, seed)
            early += e
            trained += t
            training += tr
            policies.append(policy)
            summaries.append(summary)

    write_csv(out / 'traces_early.csv', TRACE_FIELDS, early)
    write_csv(out / 'traces_trained.csv', TRACE_FIELDS, trained)
    write_csv(out / 'training.csv', ('algorithm', 'seed', 'episode', 'steps', 'return', 'falls'), training)
    write_csv(out / 'summary.csv', summaries[0].keys(), [s.values() for s in summaries])
    (out / 'policies.json').write_text(json.dumps(policies, indent=1))

    print(f'steps logged: early {len(early)}, trained {len(trained)}')
    print(f'{"mean (sd) over seeds":24}' + ''.join(f'{a:>20}' for a in ALGORITHMS))
    for key in list(summaries[0])[2:]:
        cells = []
        for algorithm in ALGORITHMS:
            values = [s[key] for s in summaries if s['algorithm'] == algorithm]
            cells.append(f'{mean(values):.3f} ({stdev(values):.3f})')
        print(f'{key:24}' + ''.join(f'{c:>20}' for c in cells))


if __name__ == '__main__':
    main()
