"""Measure common assistance from saved, audited target pairs only."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path

from large_release_measure import checked_json, ref


def analyze(measurement):
    data = checked_json(ref(measurement))
    audit = checked_json(data['audit'])
    assert audit['completed'] and audit['finite_protocol_qualified']
    manifest = checked_json(audit['input_manifest'])
    paths = {}
    for name in ('data/targets.jsonl', 'controller-timing.csv'):
        item = manifest['files'][name]
        assert item == ref(item['path'])
        if name in data['sources']:
            assert data['sources'][name] == item
        paths[name] = Path(item['path'])
    targets = [{}, {}]
    for row in map(json.loads, paths['data/targets.jsonl'].open()):
        if row['axis'] <= 2:
            targets[row['axis']-1][(row['client_id'], row['sequence'])] = row['target']
    # One controller owns each saved ACTIVE dispatch; reject ambiguous pairs.
    sources = set(s for table in targets for s, _ in table)
    begin = audit['active_plan']['begin']
    samples = []
    for row in csv.DictReader(line for line in paths['controller-timing.csv'].open()
                              if not line.startswith('#')):
        if int(row['kind']) in (1, 2) or int(row['phase']) != 3:
            continue
        t = float(row['control_time']) - begin
        if not 3 <= t < 23:
            continue
        seq = [int(row['target_sequence_'+s]) for s in 'ab']
        possible = [s for s in sources if all((s, seq[i]) in targets[i] for i in range(2))]
        assert len(possible) == 1
        pair = [targets[i][possible[0], seq[i]] for i in range(2)]
        assert pair[0]['velocity'] == pair[1]['velocity'] and pair[0]['kd'] == pair[1]['kd']
        velocity = pair[0]['velocity']
        decoded_v = int((velocity+50)*4095/100)*100/4095-50
        decoded_d = int(pair[0]['kd']*4095/5)*5/4095
        correction = (velocity-decoded_v)*decoded_d
        common = .5*(pair[0]['torque']+pair[1]['torque'])-correction
        assert math.isfinite(common) and abs(common) <= .06+1e-12
        samples.append((t, common))
    assert len(samples) > 9000
    absolute = sorted(abs(x) for _, x in samples)
    return dict(trial=data['trial'], measurement=ref(measurement), analysis=ref(__file__),
        samples=len(samples), nonzero_fraction=sum(x > 1e-10 for x in absolute)/len(absolute),
        per_axis_absolute_mean_Nm=statistics.mean(absolute),
        per_axis_absolute_median_Nm=statistics.median(absolute),
        per_axis_absolute_p95_Nm=absolute[int(.95*(len(absolute)-1))],
        per_axis_absolute_peak_Nm=max(absolute),
        scope='3–23 s target-pair common FF after removing native velocity quantization correction; '
              'equal/opposite spring cancels. This is commanded assistance, not measured shaft work.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('measurement', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = analyze(args.measurement)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(json.dumps(result, indent=2))
