"""Read-only post-run native81 audit. Never used to enable or command a motor."""
import math
import struct
from collections import Counter, defaultdict


def require(condition, message):
    if not condition:
        raise ValueError(message)


def audit_output(rows, source, bus_epoch, proof):
    """Join every valid output message to unique acquisition-time CAN witnesses.

    Missing telemetry remains missing; this function neither interpolates it nor
    treats an optional observation failure as a motor fault or a tracking pass.
    """
    require(proof['fc_ns'] and proof['fd_ns'] > proof['fc_ns'], 'Missing activation/STOP')
    wire = defaultdict(list)
    for row in rows:
        if row['kind'] in ('TX', 'RX'):
            v = row['value']
            wire[(row['kind'], v['id'], v['ns'])].append(v)
    samples, terminals, seen, lineage = [], [], set(), {}
    for row in rows:
        if row['kind'] != 'output81':
            continue
        v = row['value']
        require(v['source_id'] == source and v['bus_epoch'] == bus_epoch,
                'Output source/bus epoch mismatch')
        require(v['motor_id'] == 3 and v['register_address'] == 81 and
                v['sensor'] == 'output_encoder', 'Output sensor identity mismatch')
        require(not v['device_sample_time_known'], 'Unproven device sample time')
        require(v['direction'] == 1 and v['software_offset'] == 0,
                'Output metadata mapping changed')
        require(v['observation_id'] > 0 and v['observation_epoch'] > 0,
                'Missing observation identity')
        identity = (v['observation_epoch'], v['observation_id'])
        require(identity not in seen, 'Duplicate observation terminal')
        seen.add(identity)
        require(v['task_id'] in (0, proof['task_id']), 'Unexpected observation task')
        previous = lineage.setdefault(v['observation_epoch'], v['task_id'])
        require(previous == v['task_id'], 'Observation epoch reused across task handover')
        require(v['state'] in (1, 2, 3, 4), 'Unknown observation terminal')
        terminals.append(dict(id=v['observation_id'], epoch=v['observation_epoch'],
                              state=v['state'], valid=v['valid'], locked=v['session_locked']))
        if not v['valid']:
            require(v['state'] != 1, 'Complete observation lacks valid value')
            continue
        require(v['state'] == 1 and not v['session_locked'], 'Invalid usable terminal')
        requested, sent, received, completed = (
            v[k] for k in ('requested_steady', 'tx_steady', 'rx_steady', 'completed_steady'))
        require(proof['fc_ns'] <= requested <= sent < received <= completed < proof['fd_ns'],
                'Observation outside live activation or invalid timestamp order')
        require(completed - requested < 20_000_000, 'Original query deadline exceeded')
        tx = wire[('TX', 2047, sent)]
        rx = wire[('RX', 0, received)]
        require(len(tx) == len(rx) == 1, 'Missing or ambiguous raw TX/RX witness')
        require(tx[0]['data'] == [3, 0, 51, 81, 0, 0, 0, 0] and
                rx[0]['data'][:4] == [3, 0, 51, 81] and len(rx[0]['data']) == 8,
                'Raw reply/request sensor mismatch')
        raw = struct.unpack('<I', bytes(rx[0]['data'][4:]))[0]
        value = struct.unpack('<f', bytes(rx[0]['data'][4:]))[0]
        require(raw == v['raw_value'] and math.isfinite(value) and value == v['output_position'],
                'Output value differs from raw finite float32 reply')
        samples.append(dict(id=v['observation_id'], epoch=v['observation_epoch'],
                            task=v['task_id'], requested_ns=requested, tx_ns=sent,
                            rx_ns=received, completed_ns=completed, position=value,
                            latency_ms=(completed-requested)*1e-6))
    samples.sort(key=lambda v: v['rx_ns'])
    require(all(a['rx_ns'] < b['rx_ns'] for a, b in zip(samples, samples[1:])),
            'Repeated output acquisition time')
    return dict(valid=len(samples), terminal_counts=dict(Counter(v['state'] for v in terminals)),
                samples=samples, terminals=terminals, observed_task_by_epoch=lineage,
                device_sample_time_known=False, tracking_pass_claimed=False)
