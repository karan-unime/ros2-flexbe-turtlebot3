"""Tests for the FlexBE log converter."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mine_robot as mr  # noqa: E402

# Shortened from a real log: one state that asks for approval and one that does not.
LOG = """\
- {'time': 100.0, 'behavior': 'SquarePatrol', 'autonomy': 1, 'logger': 'flexbe.initialize', 'loglevel': 'INFO'}
- {'time': 100.1, 'name': 'Forward1', 'path': '/Forward1', 'event': 'start', 'duration': 0.0, 'logger': 'flexbe.events'}
- {'time': 101.5, 'name': 'Forward1', 'path': '/Forward1', 'event': 'enter', 'duration': 0.5, 'logger': 'flexbe.events'}
- {'time': 104.0, 'name': 'Forward1', 'type': 'request', 'request': 'done', 'autonomy': 1, 'logger': 'flexbe.operator'}
- {'time': 109.5, 'name': 'Forward1', 'path': '/Forward1', 'outcome': 'done', 'logger': 'flexbe.outcomes'}
- {'time': 109.6, 'name': 'Forward1', 'path': '/Forward1', 'event': 'exit', 'duration': 0.0, 'logger': 'flexbe.events'}
- {'time': 110.0, 'name': 'Turn1', 'path': '/Turn1', 'event': 'enter', 'duration': 0.0, 'logger': 'flexbe.events'}
- {'time': 113.0, 'name': 'Turn1', 'path': '/Turn1', 'outcome': 'done', 'logger': 'flexbe.outcomes'}
"""


def test_one_event_per_outcome_with_its_times():
    behavior, autonomy, started, steps = mr.read_log(LOG)
    assert (behavior, autonomy, started) == ('SquarePatrol', 1, 100.0)
    assert [s['activity'] for s in steps] == ['Forward1_done', 'Turn1_done']
    assert [s['active_s'] for s in steps] == pytest.approx([3.0, 3.0])
    assert [s['waiting_s'] for s in steps] == pytest.approx([5.5, 0.0])
    assert [s['asked'] for s in steps] == [1, 0]


def test_program_has_one_fixed_order():
    assert mr.program_steps(mr.BEHAVIOR.read_text()) == [
        'LogStart_done', 'Forward1_done', 'Turn1_done', 'Forward2_done', 'Turn2_done',
        'Forward3_done', 'Turn3_done', 'Forward4_done', 'Turn4_done', 'StopRobot_done']


def test_branch_is_refused():
    source = "X.add('A', S(), transitions={'yes': 'A', 'no': 'end'})"
    with pytest.raises(ValueError):
        mr.program_steps(source)


def test_rule_origin():
    def run(*names):
        return {'steps': [{'activity': n} for n in names]}

    rows, variants = mr.mine([run('a', 'b')] * 10, ['a', 'b'])
    assert variants == 1 and {r['origin'] for r in rows} == {'program'}
    rows, variants = mr.mine([run('b', 'a')] * 10, ['a', 'b'])
    assert {r['rule']: r['origin'] for r in rows}['Init(b)'] == 'observed'


def test_broken_off_run_is_not_used(tmp_path):
    """A stopped run ends with the outcome "preempted" and is missing in runs.csv."""
    (tmp_path / 'flexbe_logs').mkdir()
    (tmp_path / 'flexbe_logs' / 'good.yaml').write_text(LOG)
    (tmp_path / 'flexbe_logs' / 'stopped.yaml').write_text(LOG.replace("'Turn1', 'path': '/Turn1', 'outcome': 'done'",
                                                                       "'Turn1', 'outcome': 'preempted'"))
    (tmp_path / 'runs.csv').write_text('level,started,start_to_end_m,direction_error_deg\nlow,99.9,0.1,0.5\n')
    groups, broken_off = mr.read_runs(tmp_path, 'Turn1_done')
    assert [r['id'] for r in groups['low']] == ['good'] and groups['high'] == []
    assert broken_off == ['stopped.yaml']
