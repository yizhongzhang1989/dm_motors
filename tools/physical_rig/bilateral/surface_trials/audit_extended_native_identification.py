"""Independent wire audit for the finite task10 diagnostic, not moving release."""
import argparse
import collections
import hashlib
import json
import math
import struct
from pathlib import Path

BIN = 25 / 65535


def read(path):
    return json.loads(Path(path).read_text())


def ref(path):
    p = Path(path)
    return dict(path=str(p.resolve()), sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def decode(data):
    b = bytes.fromhex(data)
    return (b[0] & 15, b[0] >> 4, ((b[1] << 8) | b[2]) * 25 / 65535 - 12.5,
            ((b[3] << 4) | (b[4] >> 4)) * 100 / 4095 - 50,
            (((b[4] & 15) << 8) | b[5]) * 20 / 4095 - 10)


def audit(directory):
    root = Path(directory)
    result = read(root / 'RESULT.json')
    assert result['executed'] and result['normal_contract_passed'] and result['restored']
    assert all(x['exited'] and x['proc_absent'] and x['returncode'] == 0
               for x in result['terminal'].values())
    plan = read(root / 'workers/PLAN.json')
    paired = plan.get('record_position_observation', False)
    if paired:
        assert paired is True
        assert ref(plan['binding']['path']) == plan['binding']
        assert read(plan['binding']['path'])['alternating_observation_installed']
    monitor = read(root / 'workers/monitor-RESULT.json')
    owner = read(root / 'workers/owner-RESULT.json')
    for worker in (monitor, owner):
        assert worker['normal_identification_contract'] and not worker['normal_motion_contract']
        assert worker['disabled_confirmed'] and not worker['error']
    assert monitor['full_native_disabled_tail']
    rows = [json.loads(line) for line in (root / 'workers/monitor.jsonl').read_text().splitlines()]
    assert not any(x['kind'] == 'rejected_rx' for x in rows)
    raw = [x for x in rows if x['kind'] == 'native']
    tx = [x for x in rows if x['kind'] == 'tx']
    decisions = [x['data'] for x in rows if x['kind'] == 'adaptive_decision']
    assert [int(x[0]) for x in decisions] == list(range(len(decisions)))
    assert list(dict.fromkeys(int(x[8]) for x in decisions)) == [0, 1, 4, 5]
    assert all(0 <= x[1] - x[j] <= .004 for x in decisions for j in (2, 5))
    assert all(0 <= x[9] <= .35 + 1e-12 for x in decisions)
    replay = read(root / 'POLICY-REPLAY001.json')
    assert replay['completed'] and replay['decisions'] == len(decisions)
    assert replay['max_force_difference'] == 0 and replay['changed_codes'] == 0
    rec = monitor['broker_phase']
    assert rec[1] == plan['epoch'] and rec[3] == 7
    requested, brake, cstop, astop = rec[4:8]
    assert 300000000 <= cstop - brake
    assert 5000000000 <= astop - cstop < 5010000000
    armed = next(x['data'][2] for x in rows if x['kind'] == 'recovery' and x['data'][3] == 1)
    done = next(x['data'][2] for x in rows if x['kind'] == 'recovery' and x['data'][3] == 7)
    stats = {}
    for axis in (1, 2, 3):
        samples = [x for x in raw if x['axis'] == axis]
        assert samples and all(a['ns'] < b['ns'] for a, b in zip(samples, samples[1:]))
        maxima = [0., 0., 0.]
        positions = []
        for x in samples:
            e = x['envelope']
            assert e['id'] == 0 and e['length'] == len(bytes.fromhex(x['data'])) == 8
            assert not e['channel'] and not any(e[k] for k in ('fd', 'brs', 'extended', 'rtr', 'error'))
            i, status, q, v, torque = decode(x['data'])
            assert i == axis and status == x['status'] and status in ((0,) if axis == 2 else (0, 1))
            assert x['ns'] <= x['at']
            delta = (q - plan['anchors'][str(axis)]['native'] + 12.5) % 25 - 12.5
            assert abs(delta) <= (.2 if axis == 2 else .015)
            assert abs(v) <= (.5 if axis == 2 else .1) and abs(torque) <= .8
            assert max(bytes.fromhex(x['data'])[6:]) < (48 if axis == 3 else 50)
            if axis == 2:
                absolute = plan['anchors']['2']['absolute'] + delta
                assert min(absolute - BIN + 334.6834718193886, -328.99126610741183 - absolute - BIN) >= .15
            maxima = [max(a, abs(b)) for a, b in zip(maxima, (delta, v, torque))]
            positions.append(q)
        first = next(x['ns'] for x in samples if x['ns'] > astop and x['status'] == 0)
        assert first - astop < 20000000
        tail = [x for x in samples if x['ns'] >= first]
        assert all(x['status'] == 0 for x in tail)
        gap = max(b['ns'] - a['ns'] for a, b in zip(tail, tail[1:]))
        assert gap < 20000000
        stats[str(axis)] = dict(first=first, last=tail[-1]['ns'], samples=len(samples),
                                tail_samples=len(tail), tail_max_gap_ms=gap / 1e6,
                                max_displacement=maxima[0], max_raw_speed=maxima[1],
                                max_torque=maxima[2], native_position_range=max(positions) - min(positions))
    joint = max(s['first'] for s in stats.values())
    assert all(s['last'] - joint >= 5000000000 for s in stats.values())
    codes = collections.Counter()
    for x in tx:
        b, e = bytes.fromhex(x['data']), x['envelope']
        assert len(b) == e['length'] == 8 and not e['channel']
        assert not any(e[k] for k in ('fd', 'brs', 'extended', 'rtr', 'error'))
        if b == bytes([255] * 7 + [253]):
            assert x['id'] in {i + 256 * mode for i in (1, 2, 3) for mode in range(4)}
            codes['STOP'] += 1
            continue
        assert x['ns'] < done
        if x['id'] == 2047:
            assert b[0] in (1, 2, 3) and b[1] == 0
            sensor_read = (b[0] in (1, 3) and b[2] == 0x33
                           and b[3] in ((80, 81) if paired else (81,))
                           and b[4:] == bytes(4))
            assert ((b[2] == 0xCC and b[3:] == bytes(5)) or
                    sensor_read)
            assert x['origin'] == 0 or (x['origin'] == 3 and b[2] == 0xCC and x['ns'] >= cstop)
            if sensor_read:
                assert x['origin'] == 0
                assert x['token'] == plan['tokens'][plan['namespace'] + f'/motor_{b[0]}/motor_controller']
            codes['query' if b[2] == 0xCC else f'read_RID{b[3]}'] += 1
            continue
        assert x['id'] in (1, 3)
        if b == bytes([255] * 7 + [252]):
            codes['enable'] += 1
            continue
        assert b[:5] == bytes.fromhex('7fff7ff000')
        kd, ff = (b[5] << 4) | (b[6] >> 4), ((b[6] & 15) << 8) | b[7]
        if kd == 0:
            assert ff == 2047 and x['ns'] < armed
        elif x['id'] == 1:
            assert (kd, ff) == (819, 2050) and x['ns'] < astop
        else:
            assert x['ns'] < cstop and 164 <= kd <= 491
            baseline = math.floor(2047.5 + 2.5 * kd * 5 / 4095 + .5)
            assert 0 <= baseline - ff <= 72
            if ff != baseline:
                context = x['context']
                assert x['ns'] >= armed and x['origin'] == 0
                assert context['source'] == 'finite_identification_owner'
                assert context['publisher'] == 'driver-native-identification'
        codes['MIT'] += 1
    assert codes['enable'] == 2
    for d in decisions[:-1]:
        matched = [x for x in tx if x['id'] == 3 and x['origin'] == 0
                   and abs(x['context']['accepted'] * 1e-9 - d[1]) < 1e-9]
        assert matched
        expected = bytes.fromhex('7fff7ff000') + bytes([int(d[10]) >> 4,
                   ((int(d[10]) & 15) << 4) | (int(d[11]) >> 8), int(d[11]) & 255])
        assert all(bytes.fromhex(x['data']) == expected for x in matched)
    neutral = [x for x in tx if x['id'] == 3 and brake <= x['ns'] <= requested]
    assert neutral and all(x['data'] == '7fff7ff0000a4800' and x['origin'] == 0 for x in neutral)
    assert neutral[-1]['ns'] - neutral[0]['ns'] >= 300000000
    assert max(b['ns'] - a['ns'] for a, b in zip(neutral, neutral[1:])) < 4000000
    release = next(x for x in decisions if x[8] == 4)
    assert all(x[9] == 0 for x in decisions if x[0] >= release[0])
    assert .348 - 1e-9 <= decisions[-1][1] - release[1] < .353
    assert 0 <= cstop * 1e-9 - decisions[-1][1] < .02
    raw_index = {(x['axis'], x['ns']): x for x in raw}
    for d in decisions:
        for axis, index in ((1, 2), (3, 5)):
            matches = [x for (i, ns), x in raw_index.items()
                       if i == axis and abs(ns * 1e-9 - d[index]) < 1e-9]
            assert len(matches) == 1
            _, _, q, v, _ = decode(matches[0]['data'])
            assert abs(q - d[index + 1]) < 1e-12 and abs(v - d[index + 2]) < 1e-12
    sensor = {}
    used = set()
    for axis in (1, 3):
        requests = [x for x in tx if x['id'] == 2047
                    and x['data'] == bytes([axis, 0, 51, 81, 0, 0, 0, 0]).hex()]
        received = [x for x in rows if x['kind'] == 'output_register_reply' and x['axis'] == axis]
        assert len(received) >= 20
        delays, values = [], []
        for x in received:
            b, e = bytes.fromhex(x['data']), x['envelope']
            assert b[:4] == bytes([axis, 0, 51, 81]) and e['id'] == 0 and e['length'] == 8
            assert not e['channel'] and not any(e[k] for k in ('fd', 'brs', 'extended', 'rtr', 'error'))
            assert x['ns'] <= x['at'] and x['sensor'] == 'output_encoder' and not x['device_sample_time_known']
            assert x['value'] == struct.unpack('<f', b[4:])[0]
            assert x['raw_word'] == struct.unpack('<I', b[4:])[0]
            req = max((t for t in requests if t['ns'] < x['ns']), key=lambda t: t['ns'])
            key = (axis, req['ns'])
            assert key not in used
            used.add(key)
            delay = x['ns'] - req['ns']
            assert 0 < delay < 4000000
            delays.append(delay)
            values.append(x['value'])
        sensor[str(axis)] = dict(replies=len(received), requests=len(requests),
                                 max_roundtrip_ms=max(delays) / 1e6,
                                 value_range=max(values) - min(values),
                                 device_sample_time_known=False)
    readiness = read(root / 'workers/WORKER-READINESS001.json')
    go = read(root / 'workers/GO.json')
    assert set(readiness) == {'owner', 'monitor'}
    for role, proof in readiness.items():
        identity = read(root / 'workers' / (role + '-READY.json'))
        assert proof['pid'] == identity['pid'] == result['terminal'][role]['identity']['pid']
        assert proof['role'] == role and proof['epoch'] == plan['epoch']
        assert proof['source'] == plan['source']['sha256'] and proof['ready'] and proof['endpoints']
        assert proof['observed_ns'] - proof['stable_since_ns'] >= 50000000
        assert 0 <= go['at'] - proof['observed_ns'] < 20000000
        assert set(proof['native_ages_ns']) == {'1', '2', '3'}
        assert all(0 <= x < 20000000 for x in proof['native_ages_ns'].values())
        assert all(0 <= proof[key] < limit for key, limit in
                   (('B_receive_age_ns', 20000000), ('B_callback_age_ns', 20000000), ('bus_age_ns', 100000000)))
    assert all(x['id'] == 2047 for x in tx if x['ns'] < go['at'])
    binding = read(result['current_binding']['path'])
    assert ref(result['current_binding']['path']) == result['current_binding']
    restoration = read(binding['raw_audit']['path'])
    assert restoration['passed'] and restoration['all_ABC_actual_disabled']
    return dict(passed=True, source=ref(__file__), trial=ref(root / 'RESULT.json'),
                policy_replay=ref(root / 'POLICY-REPLAY001.json'), raw=stats, decisions=len(decisions),
                wire_counts=dict(codes), output_encoder=sensor, release_tick=release[0],
                pre_go_readiness=ref(root / 'workers/WORKER-READINESS001.json'),
                prepare_after_initial_READY_ms=(go['at']-min(read(root / 'workers' / (role+'-READY.json'))['at'] for role in readiness))/1e6,
                release_to_stop_s=decisions[-1][1] - release[1],
                normal_handoff_ms=(cstop * 1e-9 - decisions[-1][1]) * 1000,
                release_time=release[1], pulse_peak=max(x[9] for x in decisions),
                c_neutral_brake_ms=(cstop - brake) / 1e6, a_hold_ms=(astop - cstop) / 1e6,
                disabled_span_s=min(s['last'] - joint for s in stats.values()) / 1e9,
                restored_binding=result['current_binding'], diagnostic_only=True,
                moving_release_qualified=False, full_bilateral_qualified=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = audit(args.directory)
    with args.output.open('x') as handle:
        json.dump(result, handle, indent=2)
    print(json.dumps(result))
