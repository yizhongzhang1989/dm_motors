"""Audit finite ARM/moving/end-of-plan input and both-disabled tails in offline models.

This does not certify a real fault response or its transport timing.
"""
import csv
import math
import gzip
import json
from trace_archive import digest, compressed_digest
from model_prefix_archive import open_text as open_prefix_archive
import numpy as np
from ac_independent_actual_audit import mit
from ac_torque_release_model import command_bytes
from ac_loading_raw_review import qualify_tail


def _open_csv(path):
    if path.exists():return path.open()
    prefix=path.with_name(path.name+'.prefix-archive.json')
    if prefix.exists():return open_prefix_archive(prefix)
    manifest=path.with_name(path.name+'.archive.json')
    record=json.loads(manifest.read_text());packed=record['archive'];raw=record['original']
    assert digest(packed['path'])==packed['sha256']
    assert compressed_digest(packed['path'])==(raw['sha256'],raw['size'])
    return gzip.open(packed['path'],'rt')


def exact_prefix_and_tail(case, summary, a_plan, c_plan):
    events = list(csv.DictReader(_open_csv(case / 'trace.csv.events.csv')))
    replies = list(csv.DictReader(_open_csv(case / 'trace.csv.rx.csv')))
    assert len(events) == len(replies)
    assert summary['emergency_schedule'] and summary['C_zero_applied'] is None
    expected = {1: [command_bytes(x) for x in a_plan],
                3: [command_bytes(x) for x in c_plan]}
    last, disabled, counts = {}, {}, {a: {} for a in (1, 2, 3)}
    series = {a: [] for a in counts}
    peaks = {a: 0. for a in counts}
    indices = []
    for e, r in zip(events, replies):
        a = int(e['axis']); kind = e['kind']
        sent = float(e['send_time']); app = float(e['application_time'])
        assert a == int(r['axis']) and kind == r['kind']
        assert e['feedback_hex'] == r['feedback_hex']
        assert app == float(r['sample_time'])
        assert float(e['feedback_delivery_time']) == float(r['delivery_time'])
        assert abs(app - sent - .001) < 1e-12
        counts[a][kind] = counts[a].get(kind, 0) + 1
        if a == 2:
            assert kind == 'query'
        if kind in ('enable_neutral', 'prearm_neutral'):
            assert e['command_hex'] == '7fff7ff0000007ff'
        elif kind == 'arm':
            i = min(13000, max(0, round((sent - summary['go_time']) * 500))) if a == 1 else 0
            assert e['command_hex'] == expected[a][i]
        elif kind == 'mit':
            assert a == 3
            i = round((sent - summary['go_time']) * 500)
            assert abs(sent - summary['go_time'] - i / 500) < 1e-12
            assert e['command_hex'] == expected[a][i]
            indices.append(i)
        elif kind == 'driver_hold':
            assert a == 3 and sent >= summary['go_time']+26.
            assert e['command_hex'] == expected[3][12999]
        elif kind == 'enable':
            assert a in (1, 3) and e['command_hex'] == 'fffffffffffffffc'
        elif kind == 'disable':
            assert a in (1, 3) and a not in disabled
            assert e['command_hex'] == 'fffffffffffffffd'
            disabled[a] = app
        elif kind == 'query':
            assert e['command_hex'] == bytes((a, 0, 204, 0, 0, 0, 0, 0)).hex()
        else:
            raise AssertionError(('unexpected input', kind))
        if kind not in ('enable', 'disable', 'query'):
            assert a not in disabled
            last[a] = mit(e['command_hex'])[1]
        b = bytes.fromhex(r['feedback_hex']); status = b[0] >> 4
        assert b[0] & 15 == a and status == int(r['status'])
        p = -12.5 + (b[1] * 256 + b[2]) * 25 / 65535
        v = -50 + (b[3] * 16 + (b[4] >> 4)) * 100 / 4095
        torque = -10 + ((b[4] & 15) * 256 + b[5]) * 20 / 4095
        assert all(abs(q - float(r[k])) < 1e-10 for q, k in
                   ((p, 'q'), (v, 'v'), (torque, 't')))
        effort = 0.
        if status:
            target, vd, kp, kd, ff = last[a]
            effort = kp * (target - p) + kd * (vd - v) + ff
        assert abs(effort - float(r['native_estimate'])) < 1e-10
        peaks[a] = max(peaks[a], abs(effort))
        series[a].append([float(r['delivery_time']), p, v, torque, status])
    assert disabled == {1: summary['A_fd_applied'], 3: summary['C_fd_applied']}
    # New FD may fall halfway between 500 Hz knots; include every earlier knot.
    count = max(0, min(13000, math.ceil((summary['C_fd_applied'] - .001 - summary['go_time']) * 500 - 1e-9)))
    assert indices == list(range(count))
    lo = max(summary['A_off_feedback'], summary['C_off_feedback'])
    tails = {}
    for a, values in series.items():
        values = np.asarray(values).T
        assert np.all(np.diff(values[0]) >= 0)
        assert max(np.diff(values[0])) < .002000001
        assert abs(peaks[a] - summary['axes'][a-1]['native_estimate']) < 1e-10
        if a == 2:
            assert np.all(values[4] == 0)
        tails[str(a)] = qualify_tail(values, lo, summary['end_time'])
    return dict(raw_feedback_matched=len(replies), truncated_C_samples=count,
                exact_truncated_inputs=True, driver_hold_samples=counts[3].get('driver_hold',0), native_effort_peaks=peaks,
                event_counts=counts, tails=tails, hardware_admission=False)
