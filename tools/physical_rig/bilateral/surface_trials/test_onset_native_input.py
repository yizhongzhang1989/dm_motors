"""Freshness/identity fault injection and real source-observation cursor replay."""
import copy
import json
from pathlib import Path
import sys
from onset_native_input import NativeInput
from onset_native_audit import NativeAudit
from onset_policy import Policy


def main():
    actual, binary, digest, output = sys.argv[1:]
    folder = Path(actual)
    read = lambda p: json.loads(p.read_text())
    records = read(folder/'runtime/source-RECORDS.json')
    guardian = read(folder/'runtime/guardian-RECORDS.json')
    config = read(folder/'config.json')
    decisions = [v for v in records['published'] if v['axis'] == 1]
    start = decisions[0]['due']
    tx = {v['ns']: v for v in guardian['wire'] if v['kind'] == 'TX'}
    rx = {v['ns']: v for v in guardian['wire'] if v['kind'] == 'RX'}
    source = 'session287-AC-onset'
    consumer = NativeInput(start, config['epoch'], source)
    auditor = NativeAudit(records, start, config['epoch'], source, config['direction'], tx, rx)
    available = []
    index = consumed = 0
    with Policy(binary, digest, start*1e-9, None, config['direction'], axis=1, sensor='output81_motion') as policy:
        for tick, row in enumerate(decisions):
            while index < len(records['observations']) and records['observations'][index]['at'] <= row['at']:
                available.append(records['observations'][index]); index += 1
            indices = consumer.consume(available, row['at'])
            auditor.consume(row['at'], indices, policy)
            assert policy.at(tick).reason != 6
            assert consumer.consume(available, row['at']) == []
            consumed += len(indices)
    assert consumed == auditor.cursor == 405
    first = next(v for v in records['observations'] if v['axis'] == 1 and v['value']['requested_steady'] >= start)
    mutations = {
        'invalid': ('valid', False), 'incomplete': ('state', 2), 'locked': ('session_locked', True),
        'wrong_axis': ('motor_id', 3), 'wrong_task': ('task_id', 1), 'rotor_register': ('register_address', 80),
        'wrong_sensor': ('sensor', 'motor_encoder'), 'wrong_source': ('source_id', 'other'),
        'wrong_bus_epoch': ('bus_epoch', 1), 'wrong_profile': ('profile', 'other'),
        'wrong_direction': ('direction', -1.), 'wrong_offset': ('software_offset', 1.),
        'wrong_mapping': ('mapping_p', 10.), 'unknown_device_time': ('device_sample_time_known', True),
        'zero_sequence': ('observation_id', 0), 'zero_context': ('observation_epoch', 0),
        'nonfinite': ('output_position', float('nan')), 'changed_payload': ('output_position', 4.),
        'changed_raw': ('raw_value', 0),
    }
    count = 0
    def rejected(action):
        nonlocal count
        try:
            action()
        except (AssertionError, ValueError, RuntimeError):
            count += 1
            return
        raise AssertionError('Expected native identity/freshness rejection')
    for label, (key, value) in mutations.items():
        row = copy.deepcopy(first); row['value'][key] = value
        rejected(lambda: NativeInput(start, config['epoch'], source).consume([row], row['at']))
        with Policy(binary, digest, start*1e-9, None, config['direction'], axis=1, sensor='output81_motion') as policy:
            audit = NativeAudit({'observations': [row]}, start, config['epoch'], source, config['direction'], tx, rx)
            rejected(lambda: audit.consume(row['at'], [0], policy))
    rejected(lambda: NativeInput(start, config['epoch'], source).consume([], start+50000000))
    rejected(lambda: NativeInput(start, config['epoch'], source).consume([first], first['value']['rx_steady']+20000000))
    row = copy.deepcopy(first); row['at'] = row['value']['rx_steady']+8000000
    rejected(lambda: NativeInput(start, config['epoch'], source).consume([row], row['at']))
    row = copy.deepcopy(first); row['value']['tx_steady'] = row['value']['rx_steady']+1
    rejected(lambda: NativeInput(start, config['epoch'], source).consume([row], row['at']))
    rejected(lambda: NativeInput(start, config['epoch'], source).consume([first], first['at']-1))
    lane = NativeInput(start, config['epoch'], source); lane.consume([first], first['at'])
    rejected(lambda: lane.consume([first, first], first['at']))
    second = next(v for v in records['observations'] if v['axis'] == 1 and v['value']['observation_id'] > first['value']['observation_id'])
    second = copy.deepcopy(second); second['value']['observation_epoch'] += 1
    lane = NativeInput(start, config['epoch'], source); lane.consume([first], first['at'])
    rejected(lambda: lane.consume([first, second], second['at']))
    with Policy(binary, digest, start*1e-9, None, config['direction'], axis=1, sensor='output81_motion') as policy:
        audit = NativeAudit({'observations': [first]}, start, config['epoch'], source, config['direction'], tx, rx)
        rejected(lambda: audit.consume(first['at'], [], policy))
    report = dict(passed=True,actual_observations=consumed,actual_decisions=len(decisions),rejected_faults=count,
                  hardware_io=False,scope='Source cursor uses all new native samples once; independent raw TX/RX and strict identity/freshness rejection. No closed-loop actual replay.')
    with Path(output).open('x') as stream:
        json.dump(report, stream, indent=2)
    print(report)


if __name__ == '__main__':
    main()
