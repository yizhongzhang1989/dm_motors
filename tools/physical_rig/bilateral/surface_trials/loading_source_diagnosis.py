"""Describe a recorded loading source and follower; never commands hardware.

Native PD reconstruction uses the last earlier observed TX and received feedback.
It is not a calibrated torque or a device-time causal reconstruction. Original
qualification metrics remain separate and unchanged.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


def reference(path):
    path = Path(path).resolve()
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def checked(ref):
    assert reference(ref['path']) == ref
    return json.loads(Path(ref['path']).read_text())


def command(payload):
    b = bytes.fromhex(payload)
    assert len(b) == 8
    if b[:7] == b'\xff' * 7:
        return None
    return np.array([-12.5 + int.from_bytes(b[:2], 'big') * 25 / 65535,
                     -50 + (b[2] * 16 + (b[3] >> 4)) * 100 / 4095,
                     ((b[3] & 15) * 256 + b[4]) * 500 / 4095,
                     (b[5] * 16 + (b[6] >> 4)) * 5 / 4095,
                     -10 + ((b[6] & 15) * 256 + b[7]) * 20 / 4095])


def feedback(payload):
    b = bytes.fromhex(payload)
    assert len(b) == 8
    return (b[0] & 15, -12.5 + int.from_bytes(b[1:3], 'big') * 25 / 65535,
            -50 + (b[3] * 16 + (b[4] >> 4)) * 100 / 4095,
            -10 + ((b[4] & 15) * 256 + b[5]) * 20 / 4095)


def stats(values):
    values = np.asarray(values)
    return dict(n=len(values), minimum=float(min(values)), maximum=float(max(values)),
                p05_p50_p95=np.percentile(values, [5, 50, 95]).tolist()) if len(values) else dict(n=0)


def analyze(trial, audit_path, out):
    audit = json.loads(audit_path.read_text())
    assert audit['finite_protocol_qualified'] and audit['completed']
    manifest = checked(audit['input_manifest'])
    assert Path(manifest['trial_directory']).resolve() == trial.resolve()
    names = ('data/feedback.jsonl', 'data/wire.jsonl', 'result.json', 'C-plan.csv')
    for name in names:
        assert manifest['files'][name] == reference(trial / name)
    result = json.loads((trial / 'result.json').read_text())
    assert result['execution_complete'] and result['parent_stop_confirmed']
    start = audit['active_plan']['begin']
    zero = audit['C_zero_FD']['first_raw_zero']
    raw = {i: [] for i in (1, 2, 3)}
    for row in map(json.loads, (trial / names[0]).open()):
        raw[row['axis']].append(row)
    tx, rx = [], {}
    for row in map(json.loads, (trial / names[1]).open()):
        if row['kind'] == 'TX' and row['can_id'] == 3:
            cmd = command(row['data_hex'])
            if cmd is not None:
                tx.append((row['received_steady'] * 1e-9, cmd))
        elif row['kind'] == 'RX' and row['can_id'] == 0:
            decoded = feedback(row['data_hex'])
            if decoded[0] in raw:
                key = (decoded[0], row['received_steady'])
                assert key not in rx
                rx[key] = decoded[1:]
    packet_matches = {}
    series = {}
    for axis, rows in raw.items():
        matched = 0
        for row in rows:
            stamp = round(row['receive_time'] * 1e9)
            hits = [rx[(axis, stamp + d)] for d in (-1, 0, 1) if (axis, stamp + d) in rx]
            if hits:
                assert len(hits) == 1
                assert np.max(abs(np.asarray(hits[0]) -
                                  [row['native_position'], row['velocity'], row['torque']])) < 1e-10
                matched += 1
        assert matched > 15000
        packet_matches[axis] = matched
        a = np.array([[r[k] for k in ('receive_time', 'position', 'native_position',
                                     'velocity', 'torque', 'feedback_count')] for r in rows]).T
        assert np.all(np.diff(a[0]) > 0) and max(np.diff(a[0])) < .02
        assert np.all(np.diff(a[5]) == 1)
        series[axis] = a
    tx.sort(key=lambda x: x[0])
    tt = np.array([x[0] for x in tx]); cmds = np.array([x[1] for x in tx])
    assert np.all(np.diff(tt) >= 0)
    c = series[3]; keep = (c[0] >= start) & (c[0] < zero)
    t, q, native_q, v, reported, counts = c[:, keep]
    indices = np.searchsorted(tt, t, side='right') - 1
    assert min(indices) >= 0
    held = cmds[indices]; age = t - tt[indices]
    assert np.all(held[:, 2] > 0) and max(age) < .02
    pos_error = held[:, 0] - native_q
    p = held[:, 2] * pos_error
    d = held[:, 3] * (held[:, 1] - v)
    ff = held[:, 4]; native = p + d + ff
    aligned = {i: np.interp(t, a[0], a[1]) for i, a in series.items()}
    windows, plateaus, cohorts = [], [], []
    for begin, sign in ((3, 1), (12, -1), (21, 1)):
        inside = (t >= start + begin) & (t < start + begin + 5)
        at, aq = t[inside], q[inside]
        local = []
        cuts = np.r_[0, np.flatnonzero(np.diff(aq) != 0) + 1, len(aq)]
        local_indices = np.flatnonzero(inside)
        for lo, hi in zip(cuts[:-1], cuts[1:]):
            duration = at[hi - 1] - at[lo]
            if duration < .04:
                continue
            ix = local_indices[lo:hi]
            local.append(dict(begin=float(at[lo] - start), duration=float(duration),
                              target_progress_mrad=float(sign * (held[ix[-1], 0] - held[ix[0], 0]) * 1000),
                              A_progress_mrad=float(-sign * (aligned[1][ix[-1]] - aligned[1][ix[0]]) * 1000),
                              B_progress_mrad=float(-sign * (aligned[2][ix[-1]] - aligned[2][ix[0]]) * 1000),
                              native_PD_change_Nm=float(sign * (native[ix[-1]] - native[ix[0]])),
                              native_signed=stats(sign * native[ix]),
                              reported_signed=stats(sign * reported[ix])))
        plateaus.append(dict(begin=begin, rows=local, count=len(local),
                             total_duration=sum(x['duration'] for x in local),
                             maximum_duration=max([x['duration'] for x in local], default=0)))
        rows = []
        for j in range(50):
            lo = start + begin + j * .1; hi = lo + .1
            force = (t >= lo) & (t < hi); assert sum(force) > 40
            progress = {i: float((sign if i == 3 else -sign) *
                                np.diff(np.interp([lo, hi], a[0], a[1]))[0] * 1000)
                        for i, a in series.items()}
            group = 'slow' if progress[3] < 1 else 'fast' if progress[3] > 3 else 'within'
            row = dict(begin=begin, time=float(lo - start), group=group, progress_mrad=progress,
                       native_signed=stats(sign * native[force]), reported_signed=stats(sign * reported[force]),
                       spring_signed=stats(sign * p[force]), damping_signed=stats(sign * d[force]),
                       feedforward_signed=stats(sign * ff[force]),
                       lag_mrad=stats(sign * pos_error[force] * 1000))
            rows.append(row)
        windows.extend(rows)
        for group in ('slow', 'within', 'fast'):
            selected = [x for x in rows if x['group'] == group]
            cohorts.append(dict(begin=begin, group=group, count=len(selected),
                                progress_mrad={i: stats([x['progress_mrad'][i] for x in selected]) for i in (1, 2, 3)},
                                native_window_medians=stats([x['native_signed']['p05_p50_p95'][1] for x in selected]),
                                spring_window_medians=stats([x['spring_signed']['p05_p50_p95'][1] for x in selected]),
                                reported_window_medians=stats([x['reported_signed']['p05_p50_p95'][1] for x in selected])))
    with (out / 'loading-trace.csv').open('x', newline='') as stream:
        wr = csv.writer(stream)
        wr.writerow(['time', 'A', 'B', 'C', 'C_native', 'C_target', 'C_position_error',
                     'C_reported_velocity', 'C_reported_torque', 'C_native_estimate', 'C_spring',
                     'C_damping', 'C_ff', 'TX_age'])
        wr.writerows(zip(t-start, aligned[1], aligned[2], q, native_q, held[:, 0], pos_error,
                         v, reported, native, p, d, ff, age))
    last = []
    for seconds in (.02, .05, .1, .2):
        mask = t >= zero - seconds
        last.append(dict(duration=seconds, samples=int(sum(mask)),
                         actual_C_span_mrad=float(np.ptp(q[mask]) * 1000),
                         target_C_progress_mrad=float((held[mask][-1, 0] - held[mask][0, 0]) * 1000),
                         native=stats(native[mask]), spring=stats(p[mask]), reported=stats(reported[mask]),
                         position_error_mrad=stats(pos_error[mask]*1000)))
    return dict(trial=trial.name, completed=True, zero_after_start=zero-start,
                packet_matches=packet_matches, native_kp=stats(held[:, 2]), native_kd=stats(held[:, 3]),
                tx_age=stats(age), plateaus=plateaus, fixed100ms_windows=windows, cohorts=cohorts,
                before_zero=last, trace=reference(out/'loading-trace.csv'),
                audit=reference(audit_path), inputs={name: reference(trial/name) for name in names},
                script=reference(__file__),
                scope='Descriptive fixed100ms loading-source cohorts and exact compact-code plateaus. '
                      'Code plateaus do not prove physical rest. Earlier TX/received feedback native PD is '
                      'an estimate without identified device sample time. No torque/friction calibration, '
                      'causal identification, acceptance-threshold change or hardware admission.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('trial', type=Path)
    parser.add_argument('audit', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    args.out.mkdir()
    result = analyze(args.trial, args.audit, args.out)
    with (args.out/'RESULT.json').open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(result['trial'], 'packet matches', result['packet_matches'])
    print('plateaus', [(r['begin'], r['count'], r['total_duration'], r['maximum_duration']) for r in result['plateaus']])
    print('cohorts', [(r['begin'], r['group'], r['count'], r['native_window_medians']) for r in result['cohorts']])
    print('before_zero', result['before_zero'])
