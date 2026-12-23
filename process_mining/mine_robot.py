#!/usr/bin/env python3
"""
Turn FlexBE logs of SquarePatrol into event logs, mine rules and compare the times.

Usage: python3 mine_robot.py [--data data/robot]

Reads   DATA/flexbe_logs/*.yaml  logs written by FlexBE with log_enabled:=True
        DATA/runs.csv            run list written by run_patrols.py
Writes  DATA/{high,low}.csv, .xes      one behavior run = one case, one outcome = one event
        DATA/rules_{high,low}.csv      Declare rules
        DATA/times.csv                 active and waiting time per state

active time   from entering a state until its work is done
waiting time  from the request for approval until the state is left

A FlexBE log shows that approval was requested, but not who gave it. That comes
from runs.csv, where every approval was sent by a script and none by a person.
"""

import argparse
import ast
import csv
from datetime import datetime, timezone
from pathlib import Path
from statistics import mean, stdev

import declare_miner as dm
import event_log

HERE = Path(__file__).resolve().parent
BEHAVIOR = HERE.parent / 'src/flexbe_behaviors/flexbe_behaviors/square_patrol_behavior_sm.py'
LEVELS = {1: 'low', 2: 'high'}


def program_steps(source):
    """Read the behavior source and return its steps, if only one order is possible."""
    transitions, first = {}, None
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Call) and getattr(node.func, 'attr', '') == 'add':
            name = ast.literal_eval(node.args[0])
            keyword = next(k for k in node.keywords if k.arg == 'transitions')
            transitions[name] = ast.literal_eval(keyword.value)
            first = first or name
    steps, state = [], first
    while state in transitions:
        if len(transitions[state]) != 1 or len(steps) > len(transitions):
            raise ValueError('the behavior has a branch or a loop')
        (outcome, target), = transitions[state].items()
        steps.append(f'{state}_{outcome}')
        state = target
    return steps


def read_log(text):
    """Return (behavior, autonomy, start time, steps); a step is a dict with its times."""
    behavior = autonomy = started = None
    entered, requested, steps = {}, {}, []
    for line in text.splitlines():
        entry = ast.literal_eval(line[2:])
        kind, name = entry['logger'], entry.get('name')
        if kind == 'flexbe.initialize':
            behavior, autonomy, started = entry['behavior'], entry['autonomy'], entry['time']
        elif kind == 'flexbe.events' and entry['event'] == 'enter':
            # The entry is written after on_enter, so go back to its beginning.
            entered[name] = entry['time'] - entry['duration']
            requested.pop(name, None)
        elif kind == 'flexbe.operator' and entry['type'] == 'request':
            requested.setdefault(name, entry['time'])
        elif kind == 'flexbe.outcomes':
            ready = requested.get(name, entry['time'])
            steps.append({'state': name, 'activity': f'{name}_{entry["outcome"]}', 'time': entry['time'],
                          'active_s': ready - entered[name], 'waiting_s': entry['time'] - ready,
                          'asked': int(name in requested)})
    return behavior, autonomy, started, steps


def read_runs(data, last_step):
    """Return ({level: [run, ...]}, broken-off logs), joined with runs.csv by the start time."""
    with open(data / 'runs.csv', newline='') as f:
        listed = list(csv.DictReader(f))
    groups, broken_off = {'high': [], 'low': []}, []
    for path in sorted((data / 'flexbe_logs').glob('*.yaml')):
        behavior, autonomy, started, steps = read_log(path.read_text())
        if not steps or steps[-1]['activity'] != last_step:
            broken_off.append(path.name)
            continue
        match = [r for r in listed if 0 <= started - float(r['started']) < 2]
        if behavior != 'SquarePatrol' or len(match) != 1 or match[0]['level'] != LEVELS.get(autonomy):
            raise ValueError(f'{path.name} does not fit exactly one line of runs.csv')
        groups[LEVELS[autonomy]].append({'id': path.stem, 'steps': steps, 'run': match[0]})
    if sum(map(len, groups.values())) != len(listed):
        raise ValueError('some runs have no FlexBE log')
    return groups, broken_off


def to_case(level, run):
    events = [(s['activity'], datetime.fromtimestamp(s['time'], timezone.utc),
               {'active_ms': round(s['active_s'] * 1000), 'waiting_ms': round(s['waiting_s'] * 1000),
                'approval_requested': s['asked']}) for s in run['steps']]
    return run['id'], {'autonomy': level, 'approved_by': 'script' if level == 'low' else 'nobody',
                       'start_to_end_m': run['run']['start_to_end_m'],
                       'direction_error_deg': run['run']['direction_error_deg']}, events


def mine(runs, program):
    """Mine the first 70% of the runs and check the rules on the last 30%."""
    names = sorted({s['activity'] for r in runs for s in r['steps']} | set(program))
    traces = [tuple(names.index(s['activity']) for s in r['steps']) for r in runs]
    cut = round(len(traces) * 0.7)
    mining, test = dm.measure(traces[:cut], len(names)), dm.measure(traces[cut:], len(names))
    by_program = dm.measure([tuple(names.index(p) for p in program)], len(names))
    kept = {r for r, stat in mining.items() if dm.holds(stat)}
    rows = []
    for rule in sorted(kept, key=lambda r: (dm.TEMPLATES.index(r[0]), r[1], r[2] or 0)):
        stronger = dm.implied_by(rule, kept)
        rows.append({'rule': dm.text(rule, names), 'template': rule[0],
                     'coverage': dm.coverage(mining[rule]), 'confidence': dm.confidence(mining[rule]),
                     'heldout_ok': int(dm.holds(test[rule])),
                     'origin': 'program' if dm.holds(by_program[rule]) else 'observed',
                     'implied_by': dm.text(stronger, names) if stronger else ''})
    return rows, len(set(traces))


def spread(values):
    return f'{mean(values):.3f}', f'{stdev(values):.3f}', f'{min(values):.3f}', f'{max(values):.3f}'


def times(groups):
    """Return one line per autonomy level, state and kind of time."""
    rows = []
    for level, runs in groups.items():
        series = {}
        for run in runs:
            steps = run['steps']
            for s in steps:
                series.setdefault((s['state'], 'active'), []).append(s['active_s'])
                series.setdefault((s['state'], 'waiting'), []).append(s['waiting_s'])
            active, waiting = sum(s['active_s'] for s in steps), sum(s['waiting_s'] for s in steps)
            series.setdefault(('whole run', 'active'), []).append(active)
            series.setdefault(('whole run', 'waiting'), []).append(waiting)
            series.setdefault(('whole run', 'total'), []).append(steps[-1]['time'] - steps[0]['time'])
        for (state, kind), values in series.items():
            rows.append(dict(zip(('autonomy', 'state', 'time', 'runs', 'mean_s', 'sd_s', 'min_s', 'max_s'),
                                 (level, state, kind, len(values), *spread(values)))))
    return rows


def save(path, rows):
    with open(path, 'w', newline='') as f:
        writer = csv.DictWriter(f, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description='Mine the FlexBE logs of SquarePatrol.')
    parser.add_argument('--data', type=Path, default=HERE / 'data' / 'robot')
    data = parser.parse_args().data
    program = program_steps(BEHAVIOR.read_text())
    groups, broken_off = read_runs(data, program[-1])
    print(f'broken-off runs, not used: {broken_off or "none"}')
    for level, runs in groups.items():
        cases = [to_case(level, r) for r in runs]
        event_log.write_csv(data / f'{level}.csv', cases)
        event_log.write_xes(data / f'{level}.xes', f'square_patrol_{level}', cases)
        rows, variants = mine(runs, program)
        save(data / f'rules_{level}.csv', rows)
        same = sum([s['activity'] for s in r['steps']] == program for r in runs)
        distance = [float(r['run']['start_to_end_m']) for r in runs]
        direction = [abs(float(r['run']['direction_error_deg'])) for r in runs]
        print(f'{level}: {len(runs)} runs, {sum(len(r["steps"]) for r in runs)} events, {variants} different order(s), '
              f'{same} runs follow the program order')
        print(f'  rules {len(rows)}, from the program {sum(r["origin"] == "program" for r in rows)}, '
              f'not implied {sum(not r["implied_by"] for r in rows)}')
        print(f'  start to end: mean {mean(distance):.3f} m, max {max(distance):.3f} m, '
              f'direction error: max {max(direction):.2f} degrees')
    table = times(groups)
    save(data / 'times.csv', table)
    for row in table:
        print(' '.join(f'{v!s:>10}' for v in row.values()))


if __name__ == '__main__':
    main()
