#!/usr/bin/env python3
"""
Write event logs as CSV and XES files for ProM.

A case is (case_id, case_attributes, events); an event is (activity, time, attributes).
Times must be datetime objects with a time zone.
"""

import csv
from xml.sax.saxutils import quoteattr


def write_csv(path, cases):
    """Write one line per event, with the case attributes repeated on every line."""
    first = cases[0]
    header = ['case_id', 'activity', 'timestamp', *first[1], *first[2][0][2]]
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for case_id, attributes, events in cases:
            for activity, time, extra in events:
                writer.writerow([case_id, activity, time.isoformat(timespec='milliseconds'),
                                 *attributes.values(), *extra.values()])


def _attribute(key, value):
    kind = 'int' if isinstance(value, int) else 'string'
    return f'<{kind} key={quoteattr(key)} value={quoteattr(str(value))}/>'


def write_xes(path, name, cases):
    """Write an XES log with the Concept, Lifecycle and Time extensions."""
    with open(path, 'w', encoding='utf-8') as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n'
                '<log xes.version="1.0" xes.features="" xmlns="http://www.xes-standard.org/">\n'
                '<extension name="Concept" prefix="concept" uri="http://www.xes-standard.org/concept.xesext"/>\n'
                '<extension name="Lifecycle" prefix="lifecycle" uri="http://www.xes-standard.org/lifecycle.xesext"/>\n'
                '<extension name="Time" prefix="time" uri="http://www.xes-standard.org/time.xesext"/>\n'
                '<global scope="trace"><string key="concept:name" value="unknown"/></global>\n'
                '<global scope="event"><string key="concept:name" value="unknown"/>'
                '<string key="lifecycle:transition" value="complete"/>'
                '<date key="time:timestamp" value="1970-01-01T00:00:00.000+00:00"/></global>\n'
                '<classifier name="Activity" keys="concept:name"/>\n'
                f'{_attribute("concept:name", name)}\n')
        for case_id, attributes, events in cases:
            f.write(f'<trace>{_attribute("concept:name", case_id)}')
            f.write(''.join(_attribute(k, v) for k, v in attributes.items()) + '\n')
            for activity, time, extra in events:
                f.write(f'<event>{_attribute("concept:name", activity)}'
                        '<string key="lifecycle:transition" value="complete"/>'
                        f'<date key="time:timestamp" value="{time.isoformat(timespec="milliseconds")}"/>'
                        + ''.join(_attribute(k, v) for k, v in extra.items()) + '</event>\n')
            f.write('</trace>\n')
        f.write('</log>\n')
