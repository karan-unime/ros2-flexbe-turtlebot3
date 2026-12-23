#!/usr/bin/env python3
"""
A small Declare miner in plain Python. It knows nothing about robots or grids.

A trace is one case: a sequence of activity numbers 0..n-1.

Every rule gets three numbers, all counted in cases (not in events):
  total      number of cases
  activated  cases in which the rule has something to check
  satisfied  activated cases that obey the rule from start to end

  coverage   = activated / total
  confidence = satisfied / activated

When a case activates a rule:
  Init, End, Existence, Absence, Exactly1             always
  Response family, NotResponse                        a occurs in the case
  Precedence family                                   b occurs in the case
  NotCoExistence                                      a or b occurs in the case
"""

from collections import Counter

UNARY = ('Init', 'End', 'Existence', 'Absence', 'Exactly1')
BINARY = ('Response', 'AlternateResponse', 'ChainResponse',
          'Precedence', 'AlternatePrecedence', 'ChainPrecedence',
          'NotCoExistence', 'NotResponse')
TEMPLATES = UNARY + BINARY

# Standard regular expressions; a trace obeys a rule if the whole trace matches.
REGEX = {
    'Init': 'a.*',
    'End': '.*a',
    'Existence': '[^a]*(a[^a]*)+',
    'Absence': '[^a]*',
    'Exactly1': '[^a]*a[^a]*',
    'Response': '[^a]*(a.*b)*[^a]*',
    'AlternateResponse': '[^a]*(a[^a]*b[^a]*)*[^a]*',
    'ChainResponse': '[^a]*(ab[^a]*)*[^a]*',
    'Precedence': '[^b]*(a.*b)*[^b]*',
    'AlternatePrecedence': '[^b]*(a[^b]*b[^b]*)*[^b]*',
    'ChainPrecedence': '[^b]*(ab[^b]*)*[^b]*',
    'NotCoExistence': '[^ab]*((a[^b]*)|(b[^a]*))?',
    'NotResponse': '[^a]*(a[^b]*)*[^ab]*',
}

# The same rules as small automata: {state: (after a, after b, after any other)}.
# State 0 is the start and None means broken for good. The set holds the accepting states.
AUTOMATA = {
    'Init': ({0: (1, None, None), 1: (1, 1, 1)}, {1}),
    'End': ({0: (1, 0, 0), 1: (1, 0, 0)}, {1}),
    'Existence': ({0: (1, 0, 0), 1: (1, 1, 1)}, {1}),
    'Absence': ({0: (None, 0, 0)}, {0}),
    'Exactly1': ({0: (1, 0, 0), 1: (None, 1, 1)}, {1}),
    'Response': ({0: (1, 0, 0), 1: (1, 0, 1)}, {0}),
    'AlternateResponse': ({0: (1, 0, 0), 1: (None, 0, 1)}, {0}),
    'ChainResponse': ({0: (1, 0, 0), 1: (None, 0, None)}, {0}),
    'Precedence': ({0: (1, None, 0), 1: (1, 1, 1)}, {0, 1}),
    'AlternatePrecedence': ({0: (1, None, 0), 1: (1, 0, 1)}, {0, 1}),
    'ChainPrecedence': ({0: (1, None, 0), 1: (1, 0, 0)}, {0, 1}),
    'NotCoExistence': ({0: (1, 2, 0), 1: (1, None, 1), 2: (None, 2, 2)}, {0, 1, 2}),
    'NotResponse': ({0: (1, 0, 0), 1: (1, None, 1)}, {0, 1}),
}


def all_rules(n):
    """Return every rule (template, a, b) for n activities; b is None for one-activity rules."""
    rules = [(t, a, None) for t in UNARY for a in range(n)]
    for t in BINARY:
        for a in range(n):
            for b in range(n):
                # NotCoExistence is symmetric, so keep each pair once.
                if a < b or (a != b and t != 'NotCoExistence'):
                    rules.append((t, a, b))
    return rules


def profile(trace, n):
    """
    Read a trace once and return, per template, {activity: bit mask of partners that obey}.

    For the Response family and NotResponse the key is a and the mask holds the good b;
    for the Precedence family the key is b and the mask holds the good a.
    """
    full = (1 << n) - 1
    out = {t: {} for t in BINARY if t != 'NotCoExistence'}
    response, alt_response, chain_response = out['Response'], out['AlternateResponse'], out['ChainResponse']
    before, alt_before, chain_before = out['Precedence'], out['AlternatePrecedence'], out['ChainPrecedence']
    first, last, count = {}, {}, Counter()
    recent = []  # activities seen so far, the most recent first
    seen, previous = 0, None
    for i, x in enumerate(trace):
        bit = 1 << x
        if x in first:
            between, position = 0, 0
            while recent[position] != x:
                between |= 1 << recent[position]
                position += 1
            del recent[position]
            alt_before[x] &= between
            alt_response[x] &= between
        else:
            first[x] = i
            before[x] = alt_before[x] = seen
            alt_response[x] = chain_response[x] = chain_before[x] = full
        count[x] += 1
        last[x] = i
        recent.insert(0, x)
        seen |= bit
        if previous is None:
            chain_before[x] = 0
        else:
            chain_before[x] &= 1 << previous
            chain_response[previous] &= bit
        previous = x
    if previous is not None:
        chain_response[previous] = 0
    after = 0
    for x in recent:
        response[x] = after
        alt_response[x] &= after
        after |= 1 << x
    for a in first:
        later = 0
        for b in last:
            if last[b] > first[a]:
                later |= 1 << b
        out['NotResponse'][a] = full & ~later
    return out, count, seen


def measure(traces, n):
    """Return {rule: (total, activated, satisfied)} for every rule."""
    masks = {t: Counter() for t in BINARY if t != 'NotCoExistence'}
    counts, presence, starts, ends = Counter(), Counter(), Counter(), Counter()
    total = 0
    for trace, times in Counter(tuple(t) for t in traces).items():
        total += times
        by_template, count, seen = profile(trace, n)
        presence[seen] += times
        for activity, k in count.items():
            counts[activity, min(k, 2)] += times
        if trace:
            starts[trace[0]] += times
            ends[trace[-1]] += times
        for template, per_activity in by_template.items():
            for activity, mask in per_activity.items():
                masks[template][activity, mask] += times

    present = [counts[a, 1] + counts[a, 2] for a in range(n)]
    good = Counter()
    for template, tally in masks.items():
        for (activity, mask), times in tally.items():
            for other in range(n):
                if mask >> other & 1 and other != activity:
                    good[template, activity, other] += times
    both = Counter()
    for seen, times in presence.items():
        members = [a for a in range(n) if seen >> a & 1]
        for i, a in enumerate(members):
            for b in members[i + 1:]:
                both[a, b] += times

    unary = {'Init': starts, 'End': ends, 'Existence': dict(enumerate(present)),
             'Absence': {a: total - present[a] for a in range(n)},
             'Exactly1': {a: counts[a, 1] for a in range(n)}}
    result = {}
    for rule in all_rules(n):
        template, a, b = rule
        if template in UNARY:
            result[rule] = (total, total, unary[template].get(a, 0))
        elif template == 'NotCoExistence':
            activated = present[a] + present[b] - both[a, b]
            result[rule] = (total, activated, activated - both[a, b])
        elif 'Precedence' in template:
            result[rule] = (total, present[b], good[template, b, a])
        else:
            result[rule] = (total, present[a], good[template, a, b])
    return result


def coverage(stat):
    return stat[1] / stat[0] if stat[0] else 0.0


def confidence(stat):
    return stat[2] / stat[1] if stat[1] else 0.0


def holds(stat, min_coverage=0.5, min_confidence=0.9):
    """Return True if the rule reaches both thresholds."""
    return coverage(stat) >= min_coverage and confidence(stat) >= min_confidence


def implied_by(rule, kept):
    """
    Return a stronger rule from kept that already says this, or None.

    For example ChainResponse(a, b) says more than AlternateResponse(a, b).
    """
    t, a, b = rule
    stronger = {
        'Existence': [('Init', a, None), ('End', a, None), ('Exactly1', a, None)],
        'Response': [('AlternateResponse', a, b), ('ChainResponse', a, b), ('End', b, None)],
        'AlternateResponse': [('ChainResponse', a, b)],
        'Precedence': [('AlternatePrecedence', a, b), ('ChainPrecedence', a, b), ('Init', a, None)],
        'AlternatePrecedence': [('ChainPrecedence', a, b)],
        'NotCoExistence': [('Absence', a, None), ('Absence', b, None)],
        'NotResponse': [('Absence', a, None), ('Absence', b, None),
                        ('NotCoExistence', *sorted((a, b)))] if b is not None else [],
    }.get(t, [])
    return next((s for s in stronger if s in kept), None)


def text(rule, names):
    template, a, b = rule
    return f'{template}({names[a]})' if b is None else f'{template}({names[a]}, {names[b]})'
