"""Tests for the Declare miner, the map check and the exported logs."""

import csv
import itertools
import random
import re
import sys
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import declare_miner as dm  # noqa: E402
import event_log  # noqa: E402
import mine_rl  # noqa: E402
import rl_traces as rl  # noqa: E402

A, B, C = 0, 1, 2
WORDS = [w for n in range(1, 8) for w in itertools.product((A, B, C), repeat=n)]
XES = '{http://www.xes-standard.org/}'


def as_text(word):
    return ''.join('abc'[x] for x in word)


def activated(template, word):
    if template in dm.UNARY:
        return True
    if template == 'NotCoExistence':
        return A in word or B in word
    return (B if 'Precedence' in template else A) in word


def run_automaton(template, word):
    table, accepting = dm.AUTOMATA[template]
    state = 0
    for x in word:
        if state is None:
            return False
        state = table[state][x]
    return state in accepting


@pytest.mark.parametrize('template', dm.TEMPLATES)
def test_template_equals_its_regular_expression(template):
    """Check the miner and the automaton on all 3279 words of length 1 to 7."""
    rule = (template, A, None if template in dm.UNARY else B)
    pattern = re.compile(dm.REGEX[template])
    results = set()
    for word in WORDS:
        expected = pattern.fullmatch(as_text(word)) is not None
        active = activated(template, word)
        assert run_automaton(template, word) == expected, as_text(word)
        assert dm.measure([word], 3)[rule] == (1, active, active and expected), as_text(word)
        results.add(expected)
    assert results == {True, False}


@pytest.mark.parametrize('template, good, bad', [
    ('Response', 'abab', 'aba'), ('AlternateResponse', 'acbab', 'aab'), ('ChainResponse', 'abcab', 'acb'),
    ('Precedence', 'cabb', 'ba'), ('AlternatePrecedence', 'abacb', 'abb'), ('ChainPrecedence', 'abcab', 'acb'),
    ('NotCoExistence', 'aca', 'acb'), ('NotResponse', 'bba', 'ab'), ('Exactly1', 'bac', 'aba'),
])
def test_hand_written_examples(template, good, bad):
    """Guard the regular expressions themselves against typing errors."""
    assert re.fullmatch(dm.REGEX[template], good)
    assert not re.fullmatch(dm.REGEX[template], bad)


def test_counts_over_many_cases():
    log = [(A, B), (A, B), (A, C), (C,)]
    stat = dm.measure(log, 3)['Response', A, B]
    assert stat == (4, 3, 2)
    assert dm.coverage(stat) == 0.75 and dm.confidence(stat) == pytest.approx(2 / 3)
    assert not dm.holds(stat)


def test_implied_rules_never_say_more():
    """Whenever the stronger rule is true for a word, the implied one is true too."""
    for rule in dm.all_rules(3):
        for strong in dm.all_rules(3):
            if strong != rule and dm.implied_by(rule, {strong}):
                for word in WORDS[:400]:
                    if matches(strong, word):
                        assert matches(rule, word), (strong, rule, word)


def matches(rule, word):
    template, a, b = rule
    table, accepting = dm.AUTOMATA[template]
    state = 0
    for x in word:
        state = None if state is None else table[state][0 if x == a else 1 if x == b else 2]
    return state in accepting


def number(name):
    return mine_rl.NAMES.index(name)


@pytest.mark.parametrize('rule, forced', [
    (('End', 'MoveSouth_AboveGoal', None), True),
    (('Precedence', 'MoveNorth_Start', 'MoveEast_HazardEdge'), True),
    (('Init', 'MoveNorth_Start', None), False),
    (('Absence', 'MoveSouth_HazardEdge', None), False),
    (('ChainResponse', 'MoveEast_Start', 'MoveNorth_Start'), False),
])
def test_map_check(rule, forced):
    template, a, b = rule
    assert mine_rl.forced_by_map((template, number(a), b and number(b))) == forced


def test_forced_rules_hold_for_the_random_robot():
    rng, q = random.Random(11), rl.new_q()
    log = [tuple(mine_rl.activity(s[0], s[1]) for s in rl.run_episode(q, rng, epsilon=1.0, max_steps=10 ** 6))
           for _ in range(20)]
    stats = dm.measure(log, mine_rl.N)
    forced = [r for r in stats if mine_rl.forced_by_map(r)]
    assert forced
    for rule in forced:
        assert stats[rule][1] == stats[rule][2], dm.text(rule, mine_rl.NAMES)


def test_fall_stays_inside_one_case():
    """North, East, South (fall), then the short route: one case with two starts."""
    state, trace = rl.START, []
    for action in [0, 1, 2, 0] + [1] * 11 + [2]:
        trace.append(mine_rl.activity(state, action))
        state = rl.step(state, action)[0]
    assert state == rl.GOAL
    stats = dm.measure([tuple(trace)], mine_rl.N)
    north, fall = number('MoveNorth_Start'), number('MoveSouth_HazardEdge')
    assert trace.count(north) == 2
    assert stats['Exactly1', north, None] == (1, 1, 0)
    assert stats['ChainResponse', fall, north] == (1, 1, 1)


def test_xes_and_csv_hold_the_same_events(tmp_path):
    time = datetime(2026, 1, 1, tzinfo=timezone.utc)
    cases = [('case "1" & <x>', {'seed': 1}, [('Go', time, {'row': 2}), ('Stop', time, {'row': 3})]),
             ('case 2', {'seed': 2}, [('Go', time, {'row': 1})])]
    event_log.write_xes(tmp_path / 'log.xes', 'test', cases)
    event_log.write_csv(tmp_path / 'log.csv', cases)
    from_xes = []
    for trace in ET.parse(tmp_path / 'log.xes').getroot().findall(XES + 'trace'):
        case = trace.find(XES + 'string').get('value')
        for event in trace.findall(XES + 'event'):
            values = {x.get('key'): x.get('value') for x in event}
            from_xes.append((case, values['concept:name'], values['time:timestamp'], values['row']))
    with open(tmp_path / 'log.csv', newline='') as f:
        from_csv = [(r['case_id'], r['activity'], r['timestamp'], r['row']) for r in csv.DictReader(f)]
    assert from_xes == from_csv and len(from_csv) == 3
    assert from_csv[0][0] == 'case "1" & <x>'
