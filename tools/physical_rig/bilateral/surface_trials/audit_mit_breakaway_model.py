"""Retrospective offline audit at applied native force events, never hardware admission."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path

BIN = 25 / 65535


def interpolate(times, values, at):
    if not times[0] <= at <= times[-1]:
        raise ValueError('Event window outside captured truth')
    i = bisect.bisect_left(times, at)
    if times[i] == at:
        return values[i]
    fraction = (at - times[i - 1]) / (times[i] - times[i - 1])
    return values[i - 1] + fraction * (values[i] - values[i - 1])


def audit(case, step=1 / 32000):
    result = json.loads((case / 'RESULT.json').read_text())
    codes = (result.get('native_A_D_code', 819), result.get('native_C_D_code', 491), result.get('native_C_baseline_ff', 2049))
    assert codes in ((819, 491, 2049), (491, 164, 2048), (819, 164, 2048))
    baseline = codes[2]
    with (case / 'trace.csv').open() as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    times = [r['time'] for r in rows]
    assert all(math.isfinite(v) for r in rows for v in r.values())
    assert all(b > a for a, b in zip(times, times[1:]))
    sources = {}
    source_codes = {}
    transition = result.get('C_damping_transition', False)
    previous_kd = 491
    gain_changes = []
    maximum_conditional_torque = 0.
    acquisition = {}
    reduction = neutral = None
    previous_ff = 2047
    previous_sequence = 0
    for r in rows:
        seq = int(r['sequence'])
        sources.setdefault(seq, int(r['phase']))
        ff, applied = int(r['applied_ff']), int(r['applied_sequence'])
        assert previous_sequence <= applied <= seq
        if transition:
            skd, kd = int(r['source_kd']), int(r['applied_kd'])
            assert 164 <= skd <= 491
            sb = math.floor(2047.5 + 2.5 * skd * 5 / 4095 + .5)
            sf = sb - math.floor(r['source_force'] * 4095 / 20 + .5)
            source_codes.setdefault(seq, (skd, sf))
            assert source_codes[seq] == (skd, sf)
            if applied == 0:
                assert (kd, ff) == (0, 2047)
            else:
                assert (kd, ff) == source_codes[applied]
                assert 164 <= kd <= previous_kd <= 491
                b = math.floor(2047.5 + 2.5 * kd * 5 / 4095 + .5)
                assert b - 133 <= ff <= b
                if kd != previous_kd:
                    gain_changes.append(dict(at=r['time']-step, before=previous_kd, after=kd))
                previous_kd = kd
                # Conditional bound at both internal-velocity endpoints, not
                # a claim that delayed reported velocity bounds true velocity.
                for v in (-.1, .1):
                    tau = (-50/4095-v)*kd*5/4095 + ff*20/4095-10
                    maximum_conditional_torque = max(maximum_conditional_torque, abs(tau))
                assert maximum_conditional_torque <= .8
        else:
            assert baseline - 133 <= ff <= baseline
        source_phase = sources.get(applied)
        if source_phase in (3, 4):
            if transition:
                assert kd == 164
            if ff > previous_ff and reduction is None:
                reduction = r['time'] - step
            if ff == baseline and neutral is None:
                neutral = r['time'] - step
        previous_ff, previous_sequence = ff, applied
        ns = round(r['used_acquisition'] * 1e9)
        if ns >= 0:
            values = (r['used_aq'], r['used_cq'])
            if ns in acquisition:
                assert acquisition[ns] == values
            acquisition[ns] = values
    events = {}
    for label, at in [('first_reduction_raw', reduction), ('first_neutral_raw', neutral)]:
        declared = result.get(label, -1)
        assert (at is None and declared < 0) or (at is not None and abs(at - declared) < 1e-9)
        if at is None:
            events[label] = dict(passed=False, reason='No applied event')
            continue
        report = dict(at=at, windows={})
        for window, needed, minimum in [(.02, BIN, 5), (.1, 4 * BIN, 31)]:
            points = sorted((t, q) for t, q in acquisition.items()
                            if round((at - window) * 1e9) <= t <= round(at * 1e9))
            supported = (len(points) >= minimum and 0 <= round(at * 1e9) - points[-1][0] <= 4_000_000
                         and all(b[0] - a[0] <= 20_000_000 for a, b in zip(points, points[1:])))
            values = {}
            for i, (axis, sign) in enumerate([('a', 1), ('c', -1)]):
                q = [r[axis + '_q'] for r in rows]
                truth = sign * (interpolate(times, q, at) - interpolate(times, q, at - window))
                native = sign * (points[-1][1][i] - points[0][1][i]) if points else 0
                values[axis] = dict(truth_rad=truth, native_rad=native,
                                    passed=supported and truth >= needed and native >= needed - 1e-12)
            report['windows'][str(window)] = dict(axes=values, samples=len(points), supported=supported)
        report['passed'] = all(v['passed'] for w in report['windows'].values() for v in w['axes'].values())
        events[label] = report
    return dict(events=events, damping_changes=gain_changes,
                maximum_conditional_native_torque=maximum_conditional_torque,
                passed=result['physical_guard_passed'] and result['policy_phase'] == 5
                and all(e['passed'] for e in events.values()), hardware_admission=False,
                scope='Model truth and quantized acquisitions at actual applied native reduction/neutrality; no actual-node or hardware evidence.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('case', type=Path)
    parser.add_argument('--step', type=float, default=1 / 32000)
    args = parser.parse_args()
    print(json.dumps(audit(args.case, args.step), indent=2))
