"""Saved hardware A compact/native joins for the joint detector; no motor I/O."""
import csv
import hashlib
import json
from pathlib import Path
import sys

from onset_policy import Policy
from onset_native_input import NativeInput
from onset_native_audit import NativeAudit
from joint_motion_review import CompactMotionReview


def main():
    root, binary, digest, output = sys.argv[1:]
    results = []
    for number in (26, 27, 28):
        folder = Path(root)/f'AC-paired-onset-minus-{number:03d}'
        read = lambda name: json.loads((folder/name).read_text())
        config = read('config.json')
        records, guardian = [read(f'runtime/{role}-RECORDS.json') for role in ('source', 'guardian')]
        decisions = [v for v in records['published'] if v['axis'] == 1]
        start = decisions[0]['due']
        tx, rx = [{v['ns']: v for v in guardian['wire'] if v['kind'] == kind} for kind in ('TX', 'RX')]
        consumer = NativeInput(start, config['epoch'], 'session287-AC-onset')
        auditor = NativeAudit(records, start, config['epoch'], 'session287-AC-onset', config['direction'], tx, rx)
        compact = CompactMotionReview(start*1e-9, -config['direction'])
        available = []; cursor = 0; native_hits = compact_hits = 0; compact_samples = set()
        with Policy(binary, digest, start*1e-9, None, config['direction'], axis=1, sensor='output81_joint_motion') as policy:
            for tick, row in enumerate(decisions):
                now = row['at']; a = row['A_feedback']; frame = rx[a['ns']]
                assert frame['id'] == 0 and len(frame['data']) == 8
                data = frame['data']; assert data[0] == 17  # enabled motor A compact packet
                p = -12.5 + (data[1]*256+data[2])*25/65535
                v = -50 + (data[3]*16+data[4]//16)*100/4095
                assert (p, v) == (a['position'], a['velocity'])
                assert a['ns'] <= a['received_at'] <= now and a['received_at']-a['ns'] < 8000000 and now-a['ns'] < 20000000
                assert start+tick*2000000 == row['due'] <= now <= row['due']+1000000
                policy.observe(a['ns']*1e-9, a['ns'], p, v)
                compact.observe(a['ns']*1e-9, a['ns'], p, v)
                compact_samples.add(a['ns'])
                while cursor < len(records['observations']) and records['observations'][cursor]['at'] <= now:
                    available.append(records['observations'][cursor]); cursor += 1
                indices = consumer.consume(available, now)
                if number == 28:
                    assert indices == row['native_indices']
                auditor.consume(now, indices, policy)
                assert consumer.consume(available, now) == []
                if auditor.reference.evidence['sustained']:
                    native_hits += 1
                if compact.evidence(now*1e-9)['supported']:
                    compact_hits += 1
                if abs(row['feedback_position']-records['baseline']['3']) >= .006:
                    policy.brake_for_travel_reserve()
                assert policy.at(tick, now*1e-9).reason != 6
        results.append(dict(trial=number,decisions=len(decisions),unique_compact_packets=len(compact_samples),native_observations=auditor.cursor,
                            native_sustained_decisions=native_hits,compact_supported_decisions=compact_hits,joint_motion_hits=0,
                            recorded_native_indices_exact=number==28,
                            inputs={name:dict(path=str(folder/name),sha256=hashlib.sha256((folder/name).read_bytes()).hexdigest())
                                    for name in ('config.json','runtime/source-RECORDS.json','runtime/guardian-RECORDS.json')}))
    report = dict(passed=True,cases=results,hardware_io=False,closed_loop_counterfactual=False,
                  scope='Actual source-consumed compact A feedback joined to raw bytes; native identity/time/cursor/raw TX-RX independently checked. AC028 uses exact recorded native indices; AC026/027 reconstruct native consumption from availability because their deployed policy did not consume it. AC025 lacks source A feedback, so no joint replay is claimed for it.')
    with Path(output).open('x') as stream:
        json.dump(report,stream,indent=2)
    print(dict(passed=True,cases=[{k:v for k,v in row.items() if k!='inputs'} for row in results]))


if __name__ == '__main__':
    main()
