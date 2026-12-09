"""Describe three-axis command effort from an audited unloaded26 recording.

No motor access. Earlier observed TX and received feedback are host-time aligned;
this is not a calibrated shaft-torque or physical-friction identification.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from loading_source_diagnosis import checked, command, feedback, reference, stats


def analyze(trial, audit_path, config_path, out):
    audit = json.loads(audit_path.read_text())
    assert all(audit[k] for k in ('completed', 'audit_passed',
                                 'finite_protocol_qualified', 'ABC_stop_tail_qualified'))
    manifest = checked(audit['input_manifest'])
    assert Path(manifest['trial_directory']).resolve() == trial.resolve()
    for name in ('data/feedback.jsonl', 'data/wire.jsonl', 'result.json'):
        assert manifest['files'][name] == reference(trial / name)
    cfg = json.loads(config_path.read_text())
    identities = {v['identity']['motor_id']: v['identity'] for v in cfg['axes']}
    # This decoder is deliberately restricted to the audited rig's native codec.
    assert set(identities) == {1, 2, 3}
    for i in identities.values():
        assert (i['direction'], i['pmax'], i['vmax'], i['tmax']) == (1, 12.5, 50, 10)
    result = json.loads((trial / 'result.json').read_text())
    start = result['start']
    zero = audit['C_zero_FD']['first_raw_zero']
    assert 26 <= zero - start < 26.004
    tx = {i: [] for i in identities}
    rx = {}
    for row in map(json.loads, (trial / 'data/wire.jsonl').open()):
        if row['length'] != 8:
            continue
        if row['kind'] == 'TX' and row['can_id'] in tx:
            cmd = command(row['data_hex'])
            if cmd is not None:
                tx[row['can_id']].append((row['received_steady'] * 1e-9, cmd))
        elif row['kind'] == 'RX' and row['can_id'] == 0:
            d = feedback(row['data_hex'])
            if d[0] in identities:
                key = d[0], row['received_steady']
                assert key not in rx
                rx[key] = d[1:]
    rows = {i: [] for i in identities}
    positions = {i: [] for i in identities}
    for row in map(json.loads, (trial / 'data/feedback.jsonl').open()):
        positions[row['axis']].append((row['receive_time'], row['position']))
        if start <= row['receive_time'] < zero:
            rows[row['axis']].append(row)
    positions = {i: np.asarray(v).T for i, v in positions.items()}
    for t, q in positions.values():
        assert np.all(np.diff(t) > 0) and max(np.diff(t)) < .02
    series, provenance = {}, {}
    for axis, source in rows.items():
        for r in source:
            stamp = round(r['receive_time'] * 1e9)
            hits = [rx[(axis, stamp + d)] for d in (-1, 0, 1) if (axis, stamp + d) in rx]
            assert len(hits) == 1
            assert np.max(abs(np.asarray(hits[0]) -
                              [r['native_position'], r['velocity'], r['torque']])) < 1e-10
        a = np.array([[r[k] for k in ('receive_time', 'position', 'native_position',
                                      'velocity', 'torque', 'feedback_count')]
                      for r in source]).T
        t, q, native_q, v, reported, counts = a
        assert np.all(np.diff(t) > 0) and max(np.diff(t)) < .02
        assert np.all(np.diff(counts) == 1)
        times = np.array([v[0] for v in tx[axis]])
        assert np.all(np.diff(times) >= 0)
        commands = np.array([v[1] for v in tx[axis]])
        ix = np.searchsorted(times, t, side='right') - 1
        assert min(ix) >= 0
        held = commands[ix]
        age = t - times[ix]
        assert min(age) >= 0 and max(age) < .02
        p = held[:, 2] * (held[:, 0] - native_q)
        d = held[:, 3] * (held[:, 1] - v)
        ff = held[:, 4]
        effort = p + d + ff
        assert max(abs(effort)) <= .8
        series[axis] = dict(t=t, q=q, velocity=v, reported=reported,
                            p=p, d=d, ff=ff, effort=effort, age=age)
        provenance[axis] = dict(raw_feedback_matches=len(t), tx_age=stats(age),
                                native_kp=stats(held[:, 2]), native_kd=stats(held[:, 3]))
    plateaus = []
    csv_rows = []
    for lo, c_sign in ((3, 1), (12, -1), (21, 1)):
        grid = start + lo + np.arange(2500) / 500
        aligned = {}
        details = {}
        for axis, a in series.items():
            assert a['t'][0] <= grid[0] < grid[-1] <= a['t'][-1]
            sign = c_sign if axis == 3 else -c_sign
            aligned[axis] = {k: np.interp(grid, a['t'], a[k])
                             for k in ('q', 'effort', 'reported', 'p', 'd', 'ff')}
            v = aligned[axis]
            details[axis] = dict(
                signed_effort=stats(sign * v['effort']),
                signed_reported=stats(sign * v['reported']),
                signed_damping=stats(sign * v['d']),
                signed_feedforward=stats(sign * v['ff']),
                signed_native_position_term=stats(sign * v['p']),
                signed_displacement_mrad=float(sign * (v['q'][-1] - v['q'][0]) * 1000),
                work_proxy_J=float(np.sum(.5 * (v['effort'][1:] + v['effort'][:-1]) * np.diff(v['q']))))
        a_eff = -c_sign * aligned[1]['effort']
        b_eff = -c_sign * aligned[2]['effort']
        c_eff = c_sign * aligned[3]['effort']
        common = a_eff + b_eff
        rig = c_eff + a_eff
        total = common + c_eff
        # A+B cancels ideal symmetric coupling on a common time basis. A+C
        # cancels shaft transfer only under equal-scale quasistatic assumptions.
        aggregates = dict(AB_common_signed=stats(common),
                          AC_residual_signed=stats(rig),
                          ABC_sum_signed=stats(total))
        for name, values in [('AB_common_signed', common), ('AC_residual_signed', rig),
                             ('ABC_sum_signed', total)]:
            aggregates[name]['mean'] = float(np.mean(values))
        intervals = []
        for j in range(50):
            begin = start + lo + j * .1
            ends = [begin, begin + .1]
            assert all(v[0, 0] <= ends[0] < ends[1] <= v[0, -1]
                       for v in positions.values())
            displacement = {axis: float((c_sign if axis == 3 else -c_sign) *
                                        np.diff(np.interp(ends, v[0], v[1]))[0] * 1000)
                            for axis, v in positions.items()}
            intervals.append(dict(begin=lo + j * .1, displacement_mrad=displacement))
        plateaus.append(dict(begin=lo, end=lo + 5, axes=details, aggregates=aggregates,
                             fixed100ms=intervals,
                             slow100ms_counts={axis: sum(r['displacement_mrad'][axis] < 1
                                                        for r in intervals) for axis in series}))
        csv_rows.extend(zip(grid - start, aligned[1]['q'], aligned[2]['q'], aligned[3]['q'],
                            a_eff, b_eff, c_eff, common, rig))
    with (out / 'three-axis-effort.csv').open('x') as stream:
        wr = csv.writer(stream)
        wr.writerow(['time', 'A', 'B', 'C', 'A_signed', 'B_signed', 'C_signed',
                     'AB_common', 'AC_residual'])
        wr.writerows(csv_rows)
    return dict(completed=True, trial=trial.name, audit=reference(audit_path),
                config=reference(config_path), decoder=reference(Path(__file__).with_name('loading_source_diagnosis.py')),
                source=reference(__file__), provenance=provenance, plateaus=plateaus,
                trace=reference(out / 'three-axis-effort.csv'),
                scope='Host-time command-effort reconstruction, exact raw compact feedback matches. '
                      'Signed toward prescribed plateau motion. AB sum diagnoses common effort; AC sum '
                      'is only a quasistatic equal-scale residual proxy, not isolated physical friction '
                      'or hand force. Interpolated asynchronous streams, unidentified inner timing and '
                      'torque scale limit interpretation. No acceptance or hardware admission change.')


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    for name in ('trial', 'audit', 'config', 'out'):
        p.add_argument(name, type=Path)
    args = p.parse_args()
    args.out.mkdir()
    report = analyze(args.trial, args.audit, args.config, args.out)
    with (args.out / 'RESULT.json').open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
    for row in report['plateaus']:
        print(row['begin'], {k: v['signed_effort']['p05_p50_p95'] for k, v in row['axes'].items()},
              {k: v['mean'] for k, v in row['aggregates'].items()}, row['slow100ms_counts'])
