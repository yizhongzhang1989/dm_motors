"""Independent recorded-wire audit of the finite private disabled observer fixture."""
import argparse
import bisect
import collections
import hashlib
import json
import struct
from pathlib import Path


def ref(path):
    path = Path(path)
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def audit(directory):
    directory = Path(directory)
    result = json.loads((directory / 'RESULT.json').read_text())
    assert result['completed'] and result['error'] is None
    assert all(c['reaped'] and c['returncode'] == 0 for c in result['children'])
    assert ref(directory / 'records.jsonl') == result['records']
    rows = [json.loads(s) for s in (directory / 'records.jsonl').open()]
    checkpoints = {v['name']: v for v in result['checkpoints']}
    start = int(checkpoints['idle_no_spontaneous_reads']['time'] * 1e9)
    end = int(checkpoints['finished_disabled']['time'] * 1e9)
    tx = {x['value']['received_steady']: x['value'] for x in rows if x['kind'] == 'wire_tx'}
    rx = {x['value']['received_steady']: x['value'] for x in rows if x['kind'] == 'wire_rx'}
    assert len(tx) == sum(x['kind'] == 'wire_tx' for x in rows)
    assert len(rx) == sum(x['kind'] == 'wire_rx' for x in rows)
    def compact(frame, axis):
        return frame['can_id'] == 0 and frame['length'] == 8 and frame['data'][0] & 15 == axis and frame['data'][0] >> 4 in (0, 1) and not (frame['data'][1] == 0 and frame['data'][2] in (0x33, 0x55))
    compact_frames = {a: sorted((t, f) for t, f in rx.items() if start <= t <= end and compact(f, a)) for a in (1, 2, 3)}
    stats = {}
    for a, frames in compact_frames.items():
        times = [t for t, _ in frames]
        gaps = [b - a for a, b in zip(times, times[1:])]
        states = [x['value'] for x in rows if x['kind'] == 'state' and x['axis'] == a and start <= x['host_ns'] <= end]
        assert states and all(s['ready'] and s['feedback_fresh'] and not s['host_fault'] and not s['device_fault'] for s in states)
        assert all(y['feedback_count'] >= x['feedback_count'] for x, y in zip(states, states[1:]))
        stats[str(a)] = dict(compact_count=len(times), compact_max_gap_ms=max(gaps) / 1e6,
                             compact_over_20ms=sum(g > 20_000_000 for g in gaps),
                             state_max_feedback_age_ms=max(s['feedback_age'] for s in states) * 1000)
        assert max(gaps) < 20_000_000
    bus = [x['value'] for x in rows if x['kind'] == 'bus' and start <= x['host_ns'] <= end]
    assert bus and all(v['ready'] and v['backend'] == 'sim' and not v['port'] and not v['maintenance_owner'] and not v['observer_dropped'] and not v['group_faults'] and not v['error'] for v in bus)
    assert len({v['epoch'] for v in bus}) == 1 and len({v['rejected'] for v in bus}) == 1
    # Verify requests against actual reply IDs, including the cached identical ARM.
    for req in result['requests']:
        matches = [x for x in rows if x['kind'] == 'reply' and x['axis'] == req['axis'] and x['value']['client_id'] == req['value']['client_id'] and x['value']['request_id'] == req['value']['request_id'] and x['value']['kind'] == req['value']['kind']]
        assert matches and matches[0]['value']['success'] == req['expected_success']
        # The fixture retransmits ARM8 after newer requests. The request cache's
        # monotonic sequence guard rejects that replay; it does not repeat ACK8.
        for extra in matches[1:]:
            assert req['value']['kind'] == 12 and req['value']['operation'] == 1
            assert not extra['value']['success'] and extra['value']['message'] == 'stale control request sequence'
    submissions = [x['value'] for x in rows if x['kind'] == 'submission']
    observations = []
    for row in rows:
        if row['kind'] not in ('active_observation', 'disabled_observation'):
            continue
        v = row['value']; a = row['axis']
        assert v['valid'] and v['state'] == 1 and not v['session_locked'] and not v['device_sample_time_known']
        assert v['motor_id'] == a and v['bus_epoch'] == bus[0]['epoch']
        assert v['requested_steady'] <= v['tx_steady'] < v['rx_steady'] <= v['completed_steady'] <= row['host_ns']
        assert v['completed_steady'] - v['requested_steady'] <= 20_000_000
        assert tx[v['tx_steady']]['can_id'] == 0x7ff and tx[v['tx_steady']]['data'] == [a, 0, 0x33, 80, 0, 0, 0, 0]
        f = rx[v['rx_steady']]
        assert f['can_id'] == 0 and f['data'][:4] == [a, 0, 0x33, 80]
        raw = int.from_bytes(bytes(f['data'][4:]), 'little')
        assert raw == v['raw_value'] and struct.unpack('<f', raw.to_bytes(4, 'little'))[0] == v['native_position']
        matching = [s for s in submissions if s['frame']['data'] == tx[v['tx_steady']]['data'] and s['priority'] == 3 and v['requested_steady'] <= s['sent_steady'] <= v['tx_steady']]
        assert len(matching) == 1 and not matching[0]['active'] and matching[0]['epoch'] == v['bus_epoch']
        disabled = row['kind'] == 'disabled_observation'
        assert v['source_id'] == ('reader177' if disabled else 'active177')
        times = [t for t, _ in compact_frames[a]]
        index = bisect.bisect_right(times, v['rx_steady']) - 1
        assert index >= 0 and compact_frames[a][index][1]['data'][0] >> 4 == (0 if disabled else 1)
        observations.append(row)
    intervals = []
    for req in result['requests']:
        q = req['value']; a = req['axis']
        if not (q['kind'] == 12 and q['operation'] == 1 and req['expected_success']):
            continue
        begin = int(req['sent'] * 1e9); earliest_expiry = int((req['sent'] + q['duration']) * 1e9); latest_expiry = int((req['reply_received'] + q['duration']) * 1e9)
        cancels = [r for r in result['requests'] if r['axis'] == a and r['expected_success'] and r['sent'] > req['sent'] and r['value']['operation'] == 2 and r['value']['kind'] in (2, 12)]
        cutoff = min([latest_expiry] + [int(c['reply_received'] * 1e9) for c in cancels])
        samples = [x['value'] for x in observations if x['kind'] == 'disabled_observation' and x['axis'] == a and begin <= x['value']['requested_steady'] < cutoff]
        assert samples and all(v['completed_steady'] <= cutoff for v in samples)
        times = [v['rx_steady'] for v in samples]; gaps = [b-a for a,b in zip(times,times[1:])]
        assert max(gaps, default=0) < 20_000_000
        wire = [f for t,f in tx.items() if begin <= t <= cutoff]
        assert all(f['can_id'] == 0x7ff and f['data'][2] in (0xcc, 0x33) or f['data'] == [255]*7+[0xfd] for f in wire)
        intervals.append(dict(axis=a,request_id=q['request_id'],count=len(samples),first_rx_after_request_ms=(times[0]-begin)/1e6,max_gap_ms=max(gaps,default=0)/1e6,span_ms=(times[-1]-times[0])/1e6,expires_without_renewal=cutoff==latest_expiry,last_completion_before_earliest_expiry_ms=(earliest_expiry-samples[-1]['completed_steady'])/1e6))
    assert sum(i['count'] for i in intervals) == sum(x['kind']=='disabled_observation' for x in observations)
    stops = []
    for req in result['requests']:
        if req['value']['kind'] != 2 or req['value']['operation'] != 2: continue
        a=req['axis']; begin=int(req['sent']*1e9)
        fd=next(t for t,f in sorted(tx.items()) if t>=begin and f['can_id']==a and f['data']==[255]*7+[0xfd])
        reply=next(t for t,f in sorted(rx.items()) if t>fd and compact(f,a) and f['data'][0]>>4==0)
        assert fd-begin<190_000_000 and reply-fd<50_000_000
        stops.append(dict(axis=a,request_id=req['value']['request_id'],request_to_fd_ms=(fd-begin)/1e6,fd_to_disabled_reply_ms=(reply-fd)/1e6))
    signatures = collections.Counter()
    for t,f in tx.items():
        if start<=t<=end and f['can_id'] in (1,3) and f['data'] not in ([255]*7+[0xfc],[255]*7+[0xfd]):
            signatures[(f['can_id'],tuple(f['data']))] += 1
    assert signatures
    return dict(passed=True,result=ref(directory/'RESULT.json'),records=ref(directory/'records.jsonl'),rows=len(rows),feedback=stats,observations=len(observations),disabled_intervals=intervals,stops=stops,active_payloads=[dict(axis=a,payload=list(data),count=n)for(a,data),n in signatures.items()],scope='Private simulated graph only. Timing measured from broker TX/RX steady clocks; no physical coast, timing guarantee, or full production source equivalence claimed.')


if __name__ == '__main__':
    parser=argparse.ArgumentParser();parser.add_argument('directory');parser.add_argument('output');args=parser.parse_args()
    results={mode:audit(Path(args.directory)/mode/'run') for mode in ('installed_baseline','candidate_default','candidate_enabled')}
    payloads=[{(v['axis'],tuple(v['payload']))for v in r['active_payloads']}for r in results.values()]
    assert payloads[0]==payloads[1]==payloads[2]
    with Path(args.output).open('x')as f:json.dump(dict(passed=True,source=ref(__file__),cases=results,identical_active_payload_sets=True,hardware_admission=False),f,indent=2);f.write('\n')
    print('Three private graphs: raw observer lineage, finite intervals, compact feedback, STOP and active payload audit passed.')
