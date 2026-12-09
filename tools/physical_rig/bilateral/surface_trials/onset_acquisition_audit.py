"""Saved-only independent join of source IPC to the read-only worker and recorder."""
import base64
import hashlib
import json
from pathlib import Path
from onset_frame_cdr import classic_frame


def review_acquisition(folder):
    folder = Path(folder); runtime = folder/'runtime'
    def read(path): return json.loads(path.read_text())
    config = read(folder/'config.json')
    assert config['virtual'] and config['source_acquisition_process'] is True
    source = read(runtime/'source-ACQUISITION-RECEIVED.json')
    worker = read(runtime/'acquisition-RECORDS.json')
    result = read(runtime/'acquisition-RESULT.json')
    assert result['passed'] and result['motor_publishers'] == 0
    worker_spawn = read(folder/'acquisition-SPAWN.json')
    source_spawn = read(folder/'source-SPAWN.json')
    assert source['identity']['pid'] == worker_spawn['pid'] == result['pid']
    assert source['identity']['start_ticks'] == worker_spawn['start_ticks'] == result['start_ticks']
    assert worker['peer']['pid'] == source_spawn['pid'] and worker['peer']['start_ticks'] == source_spawn['start_ticks']
    assert worker['catalog'] == source['identity']['catalog']
    assert result['config_sha256'] == hashlib.sha256((folder/'config.json').read_bytes()).hexdigest()
    assert source['close_sent'] and source['ack_received'] and worker['stop']['source_closed']['pid'] == source_spawn['pid']
    queue = worker['queue']
    assert 0 <= queue['pending_bytes'] <= queue['peak_bytes'] <= 32*1024*1024
    assert 0 <= queue['pending_packets'] <= queue['peak_packets'] <= 32768
    records = worker['records']; events = source['events']
    terminal = source['terminal_discarded']
    assert all(v['source_received'] >= worker['stop']['source_closed']['at'] for v in terminal)
    assert source['terminal_received_sequence'] == len(events)+len(terminal) == sum(v['sent'] is not None for v in records)
    assert [v['sequence'] for v in terminal] == list(range(len(events)+1, len(events)+len(terminal)+1))
    assert len(records) == result['sequence'] and len(events) == source['received'] <= len(records)
    assert [v['sequence'] for v in records] == list(range(1, len(records)+1))
    assert [v['sequence'] for v in events] == list(range(1, len(events)+1))
    assert all(b['received'] >= a['received'] for a, b in zip(records, records[1:]))
    assert all(b['source_received'] >= a['source_received'] for a, b in zip(events, events[1:]))
    logs = read(runtime/'source-RECORDS.json'); source_result = read(runtime/'source-RESULT.json')
    before_arm = config['fault'] == 'guardian_before_arm'
    if before_arm:
        # A failed guardian can prevent the source from ever entering its
        # control phase. There is then no source ENABLE, STOP, or motion window.
        assert not source_result['fc'] and not source_result['fd']
        assert source_result['source_start'] is None and source_result['final_off']
        assert source_result['problem'] == "AssertionError('independent guardian failed')"
        assert not any(logs[key] for key in ('marks', 'requests', 'published', 'inputs'))
        assert source['fallback'] is None
        closed = read(runtime/'source-CONTROL-CLOSED.json')
        assert worker['stop']['source_closed'] == closed and closed['final_off']
        first_enable, stop = 0, closed['at']
    else:
        stop = next(v for v in logs['marks'] if v['label'] == 'STOP')['at']
        first_enable = min(map(int, source_result['fc'].values()))
    capture = read(runtime/'recorder-RECORDS.json')
    rx = {(v['value']['received_steady'], v['value']['can_id'], tuple(v['value']['data'])) for v in capture['received']}
    tx = {(v['value']['frame']['received_steady'], v['value']['frame']['can_id'], tuple(v['value']['frame']['data'])) for v in capture['completed']}
    joined = {0: 0, 1: 0}; peak_delay = peak_raw_delivery = 0
    for row, event in zip(records, events+terminal):
        payload = base64.b64decode(row['payload'], validate=True)
        assert row['sent'] is not None and row['sent'] >= row['received']
        assert event['index'] == row['index'] and event['worker_received'] == row['received']
        assert event['size'] == len(payload) and event['sha256'] == row['sha256'] == hashlib.sha256(payload).hexdigest()
        assert event['source_received'] >= row['received']
        if first_enable <= event['source_received'] <= stop:
            peak_delay = max(peak_delay, event['source_received']-row['received'])
            if row['index'] in (0, 1):
                frame = classic_frame(payload)
                key = (frame.received_steady, frame.can_id, tuple(frame.data))
                assert key in (tx if row['index'] == 0 else rx), 'IPC frame absent from independent recorder'
                assert frame.received_steady <= row['received'] <= event['source_received']
                joined[row['index']] += 1
                if row['index'] == 1:
                    peak_raw_delivery = max(peak_raw_delivery, event['source_received']-frame.received_steady)
    if source_result['source_start'] is not None: assert min(joined.values()) > 0
    fallback = source['fallback']
    if fallback is not None:
        assert stop <= fallback['at'] and fallback in logs['marks']
        assert not events or events[-1]['source_received'] <= fallback['at']
        assert all(v['publish_completed'] <= stop for v in logs['published'])
    elif not before_arm:
        assert peak_raw_delivery < 8000000
    return dict(passed=True,source_received=len(events),worker_packets=len(records),
                terminal_discarded_after_control_closed=len(terminal),close_acknowledged=True,
                joined_active_TX=joined[0],joined_active_RX=joined[1],
                maximum_active_worker_to_source_ms=peak_delay/1e6,
                maximum_active_raw_to_source_ms=peak_raw_delivery/1e6,
                fallback_after_STOP=fallback is not None,queue=queue,
                before_arm_no_source_control=before_arm,
                frame_join_scope='pre-arm reception only' if before_arm else 'active control',
                active_delivery_bound_checked=not before_arm and fallback is None,
                scope='Exact IPC sequence/payload/peer and Frame join; existing control or pre-arm audit owns commands, policy and STOP. Pre-arm reception is not an active timing qualification.',
                hardware_admission=False)
