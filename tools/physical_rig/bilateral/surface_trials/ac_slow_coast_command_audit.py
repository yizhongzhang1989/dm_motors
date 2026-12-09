"""Match every frozen-input publication and every nonneutral raw A/C command.

No device sample-time inference. Repeated raw commands may match more than one
identical publication; this is reported, not called a unique sequence join.
"""
from bisect import bisect_right
import csv
import json
from pathlib import Path
from ac_slow_coast_profile import validate_plan, encode, raw_hex

FIELDS = ('position', 'velocity', 'kp', 'kd', 'torque')


def load_rows(path):
    with Path(path).open() as f:
        return [json.loads(line) for line in f]


def expected_sample(plan, times, row):
    if row['phase'] in ('probe', 'arming'):
        if row['sample_elapsed'] != 0:
            raise ValueError('Nonzero pre-GO sample time')
        index = 0
    elif row['phase'] == 'plan':
        elapsed = row['sample_elapsed']
        if not 0 <= elapsed < times[-1]:
            raise ValueError('Sample outside finite input')
        index = bisect_right(times, elapsed)-1
    else:
        raise ValueError('Unexpected setpoint phase')
    if row['mode'] != 1 or any(row[k] != float(plan[index][k]) for k in FIELDS):
        raise ValueError('Publication differs from exact zero-order-held plan sample')
    return index


def audit(trial, config, wire, stop):
    from ac_planned_coast_stop import SPEC
    assert stop['spec'] == SPEC and stop['deadline'] == stop['C_start']+SPEC['elapsed']
    assert stop['deadline'] <= stop['triggered_at'] <= stop['latest_issue'] == stop['deadline']+SPEC['issuance_window']
    trial = Path(trial)
    typed = load_rows(trial/'data/targets.jsonl')
    output = {}
    for axis, label in [(1, 'A'), (3, 'C')]:
        source = config['a_source'] if axis == 1 else config['c_source']
        with Path(config['producers'][label]['plan']['path']).open() as f:
            plan = list(csv.DictReader(f))
        validate_plan(plan, axis)
        times = [float(r['time']) for r in plan]
        summary = json.loads((trial/(label+'-summary.json')).read_text())
        records = [r for r in load_rows(trial/(label+'-commands.jsonl')) if r['message_type'] == 'MotorSetpoint']
        received = [r for r in typed if r['axis'] == axis and r['client_id'] == source]
        expected = sum(summary['axes'][str(axis)][k] for k in ('probe_count', 'arm_commands', 'plan_commands'))
        assert len(records) == len(received) == expected
        assert [r['sequence'] for r in records] == [r['sequence'] for r in received] == list(range(1,expected+1))
        published = {}; sample_lag = 0.; indices = []
        for r, got in zip(records, received):
            assert r['axis'] == axis and r['source'] == source and r['request_id'] == r['sequence']
            assert r['valid_for'] == .05 and r['hold_until_lease_expiry'] is False
            index = expected_sample(plan, times, r)
            assert r['stamp_sec'] == got['header']['stamp']['sec'] and r['stamp_nanosec'] == got['header']['stamp']['nanosec']
            assert got['target']['mode'] == r['mode'] == 1 and all(got['target'][k] == r[k] for k in FIELDS)
            assert r['monotonic_before'] <= r['monotonic_after'] and 0 <= r['publish_duration'] < .020
            if r['phase'] == 'plan':
                lag = r['monotonic_before']-summary['started']-r['sample_elapsed']
                assert -1e-8 <= lag < .020
                sample_lag = max(sample_lag, lag); indices.append(index)
            raw = raw_hex(encode(r))
            published.setdefault(raw, []).append(r['monotonic_before'])
        assert indices and all(y >= x for x,y in zip(indices, indices[1:]))
        assert indices[0] <= 10
        assert summary['started'] == stop[label+'_start']
        final_sample = summary['started']+max(r['sample_elapsed'] for r in records if r['phase']=='plan')
        assert stop['triggered_at']-.020 <= final_sample <= stop['triggered_at']+.020, 'Source prefix does not end at planned cut'
        assert max(r['monotonic_after'] for r in records) <= stop['triggered_at']+.020, 'Source publications outlived bounded abort delivery'
        matched = ambiguous = 0; max_age = 0.
        for row in wire:
            if row['kind'] != 'TX' or row['can_id'] != axis:
                continue
            raw = row['data_hex']
            if raw in ('fffffffffffffffc', 'fffffffffffffffd', '7fff7ff0000007ff'):
                continue  # The independent lifecycle audit must prove these.
            assert row['length'] == 8 and not any(row[k] for k in ('fd','error','extended','rtr'))
            stamp = row['received_steady']*1e-9
            candidates = published.get(raw, [])
            last = bisect_right(candidates, stamp)-1
            assert last >= 0 and 0 <= stamp-candidates[last] < .020, 'Raw output lacks fresh exact-plan publication'
            first = bisect_right(candidates, stamp-.020)
            ambiguous += int(last-first+1 > 1)
            max_age = max(max_age, stamp-candidates[last]); matched += 1
        assert matched
        output[label] = dict(publications=expected, final_sample=final_sample, last_publication=max(r['monotonic_after'] for r in records), plan_samples=len(indices), raw_matched=matched,
                             raw_with_multiple_identical_publications=ambiguous,
                             max_latest_matching_publication_age_s=max_age, max_sample_to_publication_s=sample_lag)
    return dict(passed=True, axes=output,
                scope='Exact planned prefix with fixed20ms source-stop bound; sample/log/typed joins; every raw nonneutral command matches a fresh identical published command. Repeated tuples are not uniquely assigned to source sequence. Physical guards and neutral/FD protocol are separate mandatory audits.')
