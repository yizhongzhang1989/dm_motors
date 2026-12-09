#!/usr/bin/env python3
"""Audit disabled native timing and show surrounding polling TX completions.

The acquired timestamp is assigned by the broker's host parser, not the motor.
Polling queries and replies have no transaction ID; nearby rows show timing
context, not a claimed one-to-one query/reply match.
"""
import argparse
import bisect
import csv
import hashlib
import json
from pathlib import Path
import statistics


def rows(path):
    with path.open() as f:
        return [{k: v if k == 'data' else int(v) for k, v in row.items()}
                for row in csv.DictReader(f)]


def stats(values):
    assert values and min(values) >= 0
    return dict(count=len(values), maximum_ms=max(values) / 1e6,
                p99_ms=statistics.quantiles(values, n=100, method='inclusive')[98] / 1e6,
                over4ms=sum(v > 4_000_000 for v in values))


def audit(directory):
    cycles = rows(directory / 'cycles.csv')
    native = rows(directory / 'native.csv')
    tx = rows(directory / 'transmitted.csv')
    assert len(cycles) == 15000 and tx
    assert all(b['dispatch'] > a['dispatch'] for a, b in zip(tx, tx[1:]))
    allowed = {f'{i:02x}00cc0000000000' for i in (1, 2, 3)}
    assert all(r['can_id'] == 2047 and r['data'] in allowed and not r['active']
               and r['submitted'] <= r['selected'] <= r['started'] <= r['completed'] for r in tx)
    lookup = {(r['axis'], r['acquired_ns']): r for r in native}
    assert len(lookup) == len(native)
    for r in cycles:
        for axis, name in ((1, 'a'), (3, 'c')):
            n = lookup[axis, r[name + '_acquired_ns']]
            assert n['received_ns'] == r[name + '_received_ns'] <= r['at_ns']
            assert int(n['data'][:2], 16) >> 4 == 0
    lo, hi = cycles[0]['at_ns'], cycles[-1]['at_ns']
    selected_tx = [r for r in tx if lo <= r['submitted'] <= hi]
    assert all(b['dispatch'] == a['dispatch'] + 1 for a, b in zip(selected_tx, selected_tx[1:]))
    capture_gaps = [dict(previous_dispatch=a['dispatch'], next_dispatch=b['dispatch'],
                        previous_submitted_ns=a['submitted'], next_submitted_ns=b['submitted'])
                    for a, b in zip(tx, tx[1:]) if b['dispatch'] != a['dispatch'] + 1]
    axes = {}
    for axis, name in ((1, 'a'), (3, 'c')):
        points = [r for r in native if r['axis'] == axis and lo <= r['acquired_ns'] <= hi]
        polls = [r for r in tx if r['data'] == f'{axis:02x}00cc0000000000']
        polls.sort(key=lambda r: r['submitted'])
        window_polls = [r for r in polls if lo <= r['submitted'] <= hi]
        stamps = [r['submitted'] for r in polls]
        gaps = [(b['acquired_ns'] - a['acquired_ns'], a['acquired_ns'], b['acquired_ns'])
                for a, b in zip(points, points[1:])]
        context = []
        for gap, start, end in sorted(gaps, reverse=True)[:5]:
            left = bisect.bisect_left(stamps, start - 3_000_000)
            right = bisect.bisect_right(stamps, end + 2_000_000)
            context.append(dict(gap_ms=gap / 1e6, start_ns=start, end_ns=end,
                polling=[dict(dispatch=r['dispatch'], request=r['request'],
                              **{k + '_relative_ms': (r[k] - start) / 1e6
                                 for k in ('submitted', 'selected', 'started', 'completed')})
                         for r in polls[left:right]]))
        axes[name] = dict(native_intervals=stats([g[0] for g in gaps]),
            acquisition_to_callback=stats([r['received_ns'] - r['acquired_ns'] for r in points]),
            acquisition_to_cycle=stats([r['at_ns'] - r[name + '_acquired_ns'] for r in cycles]),
            polling_submission_intervals=stats([b['submitted'] - a['submitted'] for a, b in zip(window_polls, window_polls[1:])]),
            longest_native_gaps=context)
    files = {n: hashlib.sha256((directory / n).read_bytes()).hexdigest()
             for n in ('native.csv', 'cycles.csv', 'transmitted.csv', 'RESULT.json')}
    return dict(completed=True, source=str(directory.resolve()), files=files,
        auditor=dict(path=str(Path(__file__).resolve()), sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),
        cycles=len(cycles), tx_completions=len(tx), contiguous_dispatches_during_cycles=True,
        capture_dispatch_gaps=capture_gaps,
        only_disabled_polling_commands=True,
        cycles_with_any_age_over4ms=sum(any(r['at_ns'] - r[n + '_acquired_ns'] > 4_000_000
                                           for n in ('a', 'c')) for r in cycles),
        serial_write_duration=stats([r['completed'] - r['started'] for r in selected_tx]),
        queue_delay=stats([r['selected'] - r['submitted'] for r in selected_tx]), axes=axes,
        scope='Separate read-only subscriber and 500Hz snapshot thread. Host parser acquisition stamps; no device sampling timestamps, no enabled control, no query/reply sequence matching or deterministic timing guarantee.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = audit(args.directory)
    with args.output.open('x') as f:
        json.dump(result, f, indent=2)
        f.write('\n')
    print(json.dumps({k: result[k] for k in ('cycles', 'tx_completions', 'cycles_with_any_age_over4ms', 'serial_write_duration', 'queue_delay')}))


if __name__ == '__main__':
    main()
