"""Audit truncated moving-coast input and both-disabled tails in offline models.

This does not certify a real fault response or its transport timing.
"""
import csv
import math
import numpy as np
from ac_independent_actual_audit import mit
from ac_torque_release_model import command_bytes
from ac_loading_raw_review import qualify_tail


def exact_prefix_and_tail(case, summary, a_plan, c_plan):
    events = list(csv.DictReader((case / 'trace.csv.events.csv').open()))
    replies = list(csv.DictReader((case / 'trace.csv.rx.csv').open()))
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
            i = max(0, round((sent - summary['go_time']) * 500)) if a == 1 else 0
            assert e['command_hex'] == expected[a][i]
        elif kind == 'mit':
            assert a == 3
            i = round((sent - summary['go_time']) * 500)
            assert abs(sent - summary['go_time'] - i / 500) < 1e-12
            assert e['command_hex'] == expected[a][i]
            indices.append(i)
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
    count = math.ceil((summary['C_fd_applied'] - .001 - summary['go_time']) * 500 - 1e-9)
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
                exact_truncated_inputs=True, native_effort_peaks=peaks,
                event_counts=counts, tails=tails, hardware_admission=False)


def causal_policy(case, summary, entry):
    """Independent Python replay using only delivered raw compact positions.

    The model's host receive timestamp is its reply delivery time, not its
    hidden device sample time. Model observer lag is added separately.
    """
    from bisect import bisect_right
    policy = summary['moving_policy']
    assert policy['host_receive_clock'] and not policy['hardware_admission']
    assert policy['poll_phase_ns'] == entry['poll_ms'] * 1000000
    assert policy['issue_delay_ns'] == entry['issue_ms'] * 1000000
    assert policy['observer_lag_ns'] == entry['host_ms'] * 1000000
    go = round(summary['go_time'] * 1000000000)
    first, last = go + 23400000000, go + 25446000000
    log = list(csv.DictReader((case / 'trace.csv.policy.csv').open()))
    observations = {1: [], 3: []}
    with (case / 'trace.csv.rx.csv').open() as f:
        for r in csv.DictReader(f):
            a = int(r['axis']); acquired = round(float(r['delivery_time']) * 1000000000)
            if a not in observations or acquired < go:
                continue
            raw = bytes.fromhex(r['feedback_hex'])
            observations[a].append((acquired, acquired + policy['observer_lag_ns'],
                                    raw[1]*256 + raw[2], raw[0] >> 4))
    delivery = {a: [r[1] for r in rr] for a, rr in observations.items()}
    expected_times = list(range(first + policy['poll_phase_ns'], last + 1, 2000000))
    if expected_times[-1] != last:
        expected_times.append(last)
    assert log and len(log) <= len(expected_times)
    decision = None
    for row, now in zip(log, expected_times):
        assert int(row['tick']) * 31250 == now, 'Skipped or off-phase decision'
        all_fresh, all_moving = True, True
        for a, sign, prefix in ((1, 1, 'A'), (3, -1, 'C')):
            available = observations[a][:bisect_right(delivery[a], now)]
            fresh = bool(available and 0 <= now-available[-1][0] < 20000000
                         and available[-1][3] == 1)
            all_fresh &= fresh
            for width, required in ((20, 1), (100, 4)):
                points = [r for r in available if now-width*1000000 <= r[0] <= now] if fresh else []
                count = len(points)
                net = sign*(points[-1][2]-points[0][2]) if count else 0
                continuous = (all(r[3] == 1 for r in points) and
                              all(y[0]-x[0] < 20000000 for x, y in zip(points, points[1:])))
                assert int(row[prefix+str(width)]) == net
                assert int(row[prefix+'count'+str(width)]) == count
                all_moving &= fresh and continuous and count >= 2 and net >= required
        assert bool(int(row['fresh'])) == all_fresh and bool(int(row['moving'])) == all_moving
        violation = summary['first_violation']
        healthy = True
        if violation['present']:
            vt = round(violation['time']*1000000000)
            healthy = vt > now or (vt == now and violation['metric'].startswith('truth_'))
        assert bool(int(row['healthy'])) == healthy
        kind = (1 if all_moving else 2 if now == last else 0) if healthy and all_fresh else 0
        assert int(row['kind']) == kind
        if kind:
            assert decision is None and row == log[-1], 'Policy continued after first event'
            decision = dict(kind=kind,at_ns=now,bins={k:int(row[k]) for k in ('A20','A100','C20','C100')})
    if summary['guards_passed']:
        assert decision is not None
    if decision is not None:
        assert policy['kind'] == decision['kind'] and policy['decision_ns'] == decision['at_ns']
        separation = {'same':(0,0),'Afirst2':(0,.002),'Cfirst2':(.002,0),
                      'Afirst50':(0,.050),'Cfirst50':(.050,0)}[entry['order']]
        for a, offset in zip(('A','C'), separation):
            expected = decision['at_ns']*1e-9 + policy['issue_delay_ns']*1e-9 + offset + .001
            assert abs(summary[a+'_fd_applied']-expected) < 1e-12
        assert abs(summary['end_time'] - max(summary['A_off_feedback'],summary['C_off_feedback']) - 2.) < 1e-12
    else:
        assert policy['kind'] == 0 and policy['decision_ns'] == -1 and len(log) == len(expected_times)
    return dict(passed=True, causal_raw_replay=True, decision_rows=len(log), decision=decision,
                hardware_admission=False, scope='Model compact host receive/delivery only; no truth-state event predicate, no hardware freshness or native80 qualification.')


def review(case, summary, a_plan, c_plan, entry):
    return dict(passed=True, wire=exact_prefix_and_tail(case,summary,a_plan,c_plan),
                policy=causal_policy(case,summary,entry), hardware_admission=False)
