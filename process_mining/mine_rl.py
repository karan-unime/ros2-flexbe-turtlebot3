#!/usr/bin/env python3
"""
Turn the cliff-walking traces into event logs and mine Declare rules from them.

Usage: python3 rl_traces.py    (creates the traces, only needed once)
       python3 mine_rl.py [--data data]

One episode = one case. One step = one event. Activity = action + zone of the cell
in which the action starts. A fall sends the robot back to the start inside the
same case, so a case can visit the start several times.

There are four separate logs: Q-learning and SARSA, each early and trained.

Held-out episodes: in every seed, episodes whose number ends in 7, 8 or 9 (30%).
Rules are mined from the other 70% and then checked on the held-out 30%.

Origin of a rule:
  map      no route on the grid can break it (exact check, no statistics)
  random   a robot moving fully at random also reaches both thresholds
  learned  neither of these
"""

import argparse
import csv
import random
from collections import Counter, defaultdict
from datetime import datetime, timedelta, timezone
from pathlib import Path

import declare_miner as dm
import event_log
import rl_traces as rl

ZONES = ('Start', 'AboveStart', 'HazardEdge', 'AboveGoal', 'MiddleRow', 'TopRow')
NAMES = [f'{action}_{zone}' for zone in ZONES for action in rl.ACTIONS]
N = len(NAMES)
RANDOM_EPISODES = 500
RANDOM_MAX_STEPS = 10 ** 6
CLOCK_START = datetime(2026, 1, 1, tzinfo=timezone.utc)


def zone(cell):
    row, col = cell
    if row == 3:
        return 0  # Start; the goal and the cliff never start a step
    if row == 2:
        return {0: 1, rl.COLS - 1: 3}.get(col, 2)
    return 4 if row == 1 else 5


def activity(cell, action):
    return zone(cell) * 4 + action


def held_out(episode):
    return episode % 10 >= 7


def read_cases(path):
    """Return {algorithm: {(seed, episode): [(activity, outcome, row, col), ...]}}."""
    logs = defaultdict(lambda: defaultdict(list))
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            cell = int(r['row']), int(r['col'])
            act = activity(cell, rl.ACTIONS.index(r['action']))
            logs[r['algorithm']][int(r['seed']), int(r['episode'])].append((act, r['event'], *cell))
    return logs


def random_traces():
    """Return episodes of a robot that picks each of the four moves with equal chance."""
    q, rng = rl.new_q(), random.Random('random-robot')
    traces = []
    for _ in range(RANDOM_EPISODES):
        steps = rl.run_episode(q, rng, epsilon=1.0, max_steps=RANDOM_MAX_STEPS)
        if steps[-1][3] != rl.GOAL:
            raise RuntimeError('a random episode did not reach the goal')
        traces.append(tuple(activity(s[0], s[1]) for s in steps))
    return traces


def forced_by_map(rule):
    """Search all routes: True if none from start to goal breaks the rule."""
    template, a, b = rule
    table, accepting = dm.AUTOMATA[template]
    todo, seen = [(rl.START, 0)], {(rl.START, 0)}
    while todo:
        cell, state = todo.pop()
        for action in range(4):
            act = activity(cell, action)
            # State None (broken) is kept: such a route can still reach the goal.
            new = None if state is None else table[state][0 if act == a else 1 if act == b else 2]
            nxt = rl.step(cell, action)[0]
            if nxt == rl.GOAL:
                if new not in accepting:
                    return False
            elif (nxt, new) not in seen:
                seen.add((nxt, new))
                todo.append((nxt, new))
    return True


def export(out, group, cases):
    """Write one group as CSV and XES. The clock is artificial: one second per step."""
    clock, rows = CLOCK_START, []
    for (seed, episode), steps in cases.items():
        events = []
        for act, outcome, row, col in steps:
            events.append((NAMES[act], clock, {'outcome': outcome, 'row': row, 'col': col}))
            clock += timedelta(seconds=1)
        attributes = {'seed': seed, 'episode': episode, 'split': 'heldout' if held_out(episode) else 'mining',
                      'falls': sum(s[1] == 'fall' for s in steps)}
        rows.append((f'{group}_s{seed}_e{episode:03d}', attributes, events))
    event_log.write_csv(out / f'{group}.csv', rows)
    event_log.write_xes(out / f'{group}.xes', group, rows)


def mine_group(cases, random_stats, origins):
    """Mine one group. Return (statistics on the mining part, list of kept rules)."""
    split = {False: [], True: []}
    by_seed = defaultdict(list)
    for (seed, episode), steps in cases.items():
        trace = tuple(s[0] for s in steps)
        split[held_out(episode)].append(trace)
        by_seed[seed].append(trace)
    mining, test = dm.measure(split[False], N), dm.measure(split[True], N)
    seeds = [dm.measure(traces, N) for traces in by_seed.values()]

    kept = {rule for rule, stat in mining.items() if dm.holds(stat)}
    rows = []
    for rule in sorted(kept, key=lambda r: (dm.TEMPLATES.index(r[0]), r[1], r[2] or 0)):
        if rule not in origins:
            if forced_by_map(rule):
                origins[rule] = 'map'
            else:
                origins[rule] = 'random' if dm.holds(random_stats[rule]) else 'learned'
        stronger = dm.implied_by(rule, kept)
        rows.append({
            'rule': dm.text(rule, NAMES), 'template': rule[0], 'a': NAMES[rule[1]],
            'b': '' if rule[2] is None else NAMES[rule[2]],
            'coverage': dm.coverage(mining[rule]), 'confidence': dm.confidence(mining[rule]),
            'heldout_coverage': dm.coverage(test[rule]), 'heldout_confidence': dm.confidence(test[rule]),
            'heldout_ok': int(dm.holds(test[rule])), 'seeds_ok': sum(dm.holds(s[rule]) for s in seeds),
            'random_coverage': dm.coverage(random_stats[rule]),
            'random_confidence': dm.confidence(random_stats[rule]),
            'origin': origins[rule], 'implied_by': dm.text(stronger, NAMES) if stronger else '',
        })
    return mining, rows


def compare(q, sarsa):
    """Put the learned rules of both algorithms side by side, without implied rules."""
    (q_stats, q_rows), (s_stats, s_rows) = q, sarsa
    rules = {dm.text(r, NAMES): r for r in q_stats}
    q_kept, s_kept = ({r['rule']: r for r in rows} for rows in (q_rows, s_rows))
    out = []
    for name in dict.fromkeys([*q_kept, *s_kept]):
        rows = [k[name] for k in (q_kept, s_kept) if name in k]
        if rows[0]['origin'] != 'learned' or all(r['implied_by'] for r in rows):
            continue
        a, b = q_stats[rules[name]], s_stats[rules[name]]
        out.append({'rule': name, 'kept_by': 'both' if len(rows) == 2 else 'q_learning' if name in q_kept else 'sarsa',
                    'q_coverage': dm.coverage(a), 'q_confidence': dm.confidence(a),
                    'sarsa_coverage': dm.coverage(b), 'sarsa_confidence': dm.confidence(b),
                    'heldout_ok': int(all(r['heldout_ok'] for r in rows)),
                    'min_seeds_ok': min(r['seeds_ok'] for r in rows)})
    return sorted(out, key=lambda r: r['kept_by'])


def strongest(mined):
    """Learned, not implied by another rule, held-out OK and true in all 10 seeds."""
    keys = ('rule', 'coverage', 'confidence', 'heldout_confidence', 'random_coverage', 'random_confidence')
    return [{'algorithm': algorithm, **{k: r[k] for k in keys}}
            for algorithm, (_, rows) in mined.items() for r in rows
            if r['origin'] == 'learned' and not r['implied_by'] and r['heldout_ok'] and r['seeds_ok'] == len(rl.SEEDS)]


def save(path, rows):
    with open(path, 'w', newline='') as f:
        writer = csv.DictWriter(f, rows[0].keys())
        writer.writeheader()
        for row in rows:
            writer.writerow({k: f'{v:.4f}' if isinstance(v, float) else v for k, v in row.items()})


def main():
    parser = argparse.ArgumentParser(description='Export the cliff-walking logs and mine Declare rules.')
    parser.add_argument('--data', type=Path, default=Path(__file__).parent / 'data')
    data = parser.parse_args().data
    logs, rules = data / 'logs', data / 'rules'
    logs.mkdir(parents=True, exist_ok=True)
    rules.mkdir(parents=True, exist_ok=True)

    random_log = random_traces()
    random_stats = dm.measure(random_log, N)
    print(f'random robot: {len(random_log)} episodes, {sum(map(len, random_log)) / len(random_log):.0f} steps on average')

    origins = {}
    for phase in ('early', 'trained'):
        mined = {}
        for algorithm, cases in read_cases(data / f'traces_{phase}.csv').items():
            group = f'{algorithm}_{phase}'
            export(logs, group, cases)
            stats, rows = mined[algorithm] = mine_group(cases, random_stats, origins)
            save(rules / f'{group}.csv', rows)
            fell = sum(any(s[1] == 'fall' for s in steps) for steps in cases.values())
            main_rows = [r for r in rows if not r['implied_by']]
            origin = Counter(r['origin'] for r in rows)
            main_origin = Counter(r['origin'] for r in main_rows)
            print(f'\n{group}: {len(cases)} cases, {sum(map(len, cases.values()))} events, '
                  f'{fell} cases with a fall')
            print(f'  kept rules {len(rows)}: ' + ', '.join(f'{k} {origin[k]}' for k in ('map', 'random', 'learned')))
            print(f'  without implied rules {len(main_rows)}: '
                  + ', '.join(f'{k} {main_origin[k]}' for k in ('map', 'random', 'learned')))
            print(f'  pass on held-out episodes: {sum(r["heldout_ok"] for r in rows)} of {len(rows)}; '
                  f'hold in all 10 seeds: {sum(r["seeds_ok"] == 10 for r in rows)}')
        best = strongest(mined)
        save(rules / f'strongest_{phase}.csv', best)
        print(f'\n{phase}: strongest rules: {dict(Counter(r["algorithm"] for r in best))}')
        side_by_side = compare(mined['q_learning'], mined['sarsa'])
        save(rules / f'comparison_{phase}.csv', side_by_side)
        print(f'\n{phase}: learned rules, without implied ones: {dict(Counter(r["kept_by"] for r in side_by_side))}')


if __name__ == '__main__':
    main()
