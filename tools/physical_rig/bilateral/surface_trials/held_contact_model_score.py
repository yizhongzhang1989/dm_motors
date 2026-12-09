"""Score a prospectively selected constant-input contact window in saved models.

Keep protocol failures and original moving-release scores separate. A sampled
plant contact witness is conditional model evidence, never measured material
stiffness or hardware admission.
"""
import argparse
import csv
import gzip
import importlib.util
import json
from pathlib import Path

import numpy as np

from contact_model_audit import DT, feedback
from large_release_measure import checked_json
from measure import ref
from moving_windows import METRIC, METRIC_SHA
from contact_model_score import LIMITS


def score(result_path):
    result = checked_json(ref(result_path))
    selected = checked_json(result['selection'])
    window = selected['held_input_score_window']
    assert window == [7.5, 12.5]
    plan_ref = selected['plan']
    assert ref(plan_ref['path']) == plan_ref
    plan = list(csv.DictReader(Path(plan_ref['path']).open()))
    held = plan[3750:6251]
    fields = ('position', 'velocity', 'kp', 'kd', 'torque')
    assert len(held) == 2501
    assert len({tuple(row[k] for k in fields) for row in held}) == 1
    assert ref(METRIC)['sha256'] == METRIC_SHA
    spec = importlib.util.spec_from_file_location('held_metric', METRIC)
    metric = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(metric)
    output = []
    for group in result['groups']:
        entries = checked_json(group['result'])['rows']
        for item in entries:
            summary = checked_json(item['summary'])
            directory = Path(item['summary']['path']).parent
            manifest = checked_json(item['plant_trace_archive'])
            packed = manifest['archive']
            assert manifest['decoded_stream_verified']
            assert ref(packed['path'])['sha256'] == packed['sha256']
            go = summary['contact26_reverse_witness']['go_request_tick'] * DT
            assert go >= 0
            lo, hi = go + window[0], go + window[1]
            truth = []
            with gzip.open(packed['path'], 'rt') as stream:
                for row in csv.DictReader(stream):
                    stamp = float(row['time'])
                    if stamp >= hi:
                        break
                    if stamp >= lo:
                        truth.append((stamp, float(row['ac_wall_lower']),
                                      float(row['contact26_lower_penetration']),
                                      tuple(int(row['status'+str(a)]) for a in (1, 2, 3))))
            assert 9999 <= len(truth) <= 10001
            assert max(b[0]-a[0] for a, b in zip(truth, truth[1:])) < .000501
            sampled_contact = all(torque > 0 and penetration > 0 for _, torque, penetration, _ in truth)
            enabled = all(status == (1, 1, 1) for _, _, _, status in truth)
            rx = directory / 'trace.csv.rx.csv'
            samples = {a: [] for a in (1, 2, 3)}
            with rx.open() as stream:
                for row in csv.DictReader(stream):
                    stamp = int(row['transport_receive_tick']) * DT
                    if lo-.02 <= stamp <= hi+.02:
                        samples[int(row['axis'])].append((stamp, feedback(row['feedback_hex'])[2]))
            samples = {a: np.array(values) for a, values in samples.items()}
            grid = lo + np.arange(2500)/500
            assert all(v[0, 0] <= grid[0] and v[-1, 0] >= grid[-1] and
                       np.all(np.diff(v[:, 0]) > 0) and np.max(np.diff(v[:, 0])) < .02
                       for v in samples.values())
            q = {a: np.interp(grid, v[:, 0], v[:, 1]) for a, v in samples.items()}
            metrics = [metric.metric(v) for v in (q[1], q[2], q[1]-q[2])]
            values = [x['rms_3_80']*1000 for x in metrics] + [metrics[2][k]*1000
                for k in ('worst_4hz_band_rms_rad', 'rms_25_38', 'peak_to_peak')]
            output.append(dict(group=group['name'], case=item['case'],
                protocol_complete=item['complete'], guard_reason=summary.get('guard_reason'),
                window_from_GO=window, sampled_contact=sampled_contact,
                sampled_ABC_enabled=enabled, truth_samples=len(truth),
                values_mrad=values, limits_mrad=LIMITS,
                held_window_passed=sampled_contact and enabled and all(a <= b for a, b in zip(values, LIMITS)),
                sources=dict(summary=item['summary'], archive=item['plant_trace_archive'], raw=ref(rx))))
    return dict(rows=output, source=ref(result_path), selection=result['selection'],
                metric=ref(METRIC), script=ref(__file__),
                held_window_passed=sum(r['held_window_passed'] for r in output),
                protocol_complete=sum(r['protocol_complete'] for r in output),
                hardware_admission=False,
                scope='Prospective constant-input5s score plus sampled conditional plant contact. '
                      'Original protocol/moving/release failures retained; no material identification or hardware qualification.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('result', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = score(args.result)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print('held window passed', result['held_window_passed'], '/', len(result['rows']),
          'protocol complete', result['protocol_complete'])
