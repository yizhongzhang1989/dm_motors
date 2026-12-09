"""Compare indexed simulated raw replies with audited recorded B observations.

No fitting, threshold changes or hardware access. A single initial coordinate
offset is explicit; later displacement errors are retained.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from loading_source_diagnosis import checked, feedback, reference, stats

PERIOD = 25 * 65536 / 65535


def motion_stats(t, q, velocity, torque, lo, hi):
    assert t[0] <= lo < hi <= t[-1]
    mask = (t >= lo) & (t < hi)
    tt, qq = t[mask], q[mask]
    assert len(tt) > 20 and max(np.diff(tt)) < .02
    rate = float(np.polyfit(tt-tt[0], qq-qq[0], 1)[0])
    endpoint = np.interp([lo, hi], t, q)
    return dict(samples=len(tt), displacement_mrad=float((endpoint[1]-endpoint[0])*1000),
                OLS_rate_rad_s=rate, reported_velocity=stats(velocity[mask]),
                reported_torque=stats(torque[mask]),
                identical_adjacent_compact_fraction=float(np.mean(np.diff(qq) == 0)),
                reported_velocity_mean=float(np.mean(velocity[mask])),
                velocity_mean_minus_position_rate=float(np.mean(velocity[mask])-rate))


def score(root, out):
    result = json.loads((root/'RESULT.json').read_text())
    assert result['completed'] and result['no_fit'] and not result['hardware_admission']
    intent = checked(result['intent'])
    assert len(result['rows']) == 6
    reports = []
    for row in result['rows']:
        inp = checked(row['input'])
        model = checked(row['model'])
        assert row['model'] == intent['models'][row['hypothesis']]
        assert reference(row['replies']['path']) == row['replies']
        assert reference(row['truth']['path']) == row['truth']
        assert reference(inp['observed']['path']) == inp['observed']
        actual = list(csv.DictReader(Path(inp['observed']['path']).open()))
        predicted = list(csv.DictReader(Path(row['replies']['path']).open()))
        assert len(actual) == len(predicted) == inp['actual_raw_packet_matches']
        decoded = []
        for i, (a, b) in enumerate(zip(actual, predicted)):
            assert int(a['event_index']) == int(b['event_index']) == i
            assert a['tick'] == b['tick'] and a['command_hex'] == b['command_hex']
            assert int(b['reply_can_id']) == 0
            value = feedback(b['feedback_hex'])
            assert value[0] == 2
            assert bytes.fromhex(b['feedback_hex'])[0] >> 4 == int(a['status'])
            decoded.append(value[1:])
        values = np.asarray(decoded)
        t = np.asarray([int(a['rx_ns'])*1e-9 for a in actual])
        assert np.all(np.diff(t) > 0) and max(np.diff(t)) < .02
        aq = np.asarray([float(a['position']) for a in actual])
        av = np.asarray([float(a['velocity']) for a in actual])
        at = np.asarray([float(a['torque']) for a in actual])
        mq = np.unwrap(values[:, 0]*2*np.pi/PERIOD)*PERIOD/(2*np.pi)
        offset = aq[0]-mq[0]
        mq += offset
        windows = []
        for interval in inp['intervals']:
            lo, hi = interval['begin'], interval['end']
            real = motion_stats(t, aq, av, at, lo, hi)
            simulated = motion_stats(t, mq, values[:, 1], values[:, 2], lo, hi)
            grid = lo + np.arange(int((hi-lo)*500)) / 500
            ar = np.interp(grid, t, aq)
            mr = np.interp(grid, t, mq)
            err = mr-ar
            shape = (mr-mr[0])-(ar-ar[0])
            boundaries = lo + np.arange(int((hi-lo)/.1)+1)*.1
            a100 = np.diff(np.interp(boundaries, t, aq))*1000
            m100 = np.diff(np.interp(boundaries, t, mq))*1000
            corr = None
            if len(a100) > 2 and np.std(a100) > 0 and np.std(m100) > 0:
                corr = float(np.corrcoef(a100, m100)[0, 1])
            windows.append(dict(name=interval['name'], begin=lo, end=hi,
                actual=real, simulated=simulated,
                displacement_error_mrad=simulated['displacement_mrad']-real['displacement_mrad'],
                position_RMSE_from_initial_mrad=float(np.sqrt(np.mean(err**2))*1000),
                position_peak_error_from_initial_mrad=float(np.max(abs(err))*1000),
                window_increment_RMSE_mrad=float(np.sqrt(np.mean(shape**2))*1000),
                velocity_report_RMSE_rad_s=float(np.sqrt(np.mean((np.interp(grid,t,values[:,1])-np.interp(grid,t,av))**2))),
                torque_report_RMSE_Nm=float(np.sqrt(np.mean((np.interp(grid,t,values[:,2])-np.interp(grid,t,at))**2))),
                fixed100ms_actual_mrad=a100.tolist(), fixed100ms_simulated_mrad=m100.tolist(),
                fixed100ms_correlation=corr))
        trace = out/(row['label']+'-'+row['hypothesis']+'.csv')
        with trace.open('x', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['from_GO', 'actual_q', 'model_q', 'actual_v', 'model_v',
                         'actual_torque', 'model_torque'])
            wr.writerows(zip(t-inp['go'], aq, mq, av, values[:,1], at, values[:,2]))
        reports.append(dict(label=row['label'], hypothesis=row['hypothesis'],
            windows=windows, initial_coordinate_offset=offset,
            native_modulus=PERIOD, exact_indexed_replies=len(actual), input=row['input'],
            raw_replay=row['replies'], run=row['run'], model=row['model'], trace=reference(trace),
            predicted_truth_peaks=row['result'], no_parameter_fit=True))
    return dict(completed=True, rows=reports, source=reference(__file__), input=reference(root/'RESULT.json'),
                hardware_admission=False, calibration_promoted=False,
                scope='Fixed recorded-command comparisons of codec/reporting observations. One '
                'initial coordinate alignment per replay, no later fit. FIFO response indices bound '
                'by positive<20ms TX/RX delays and state transitions; actual RX time is used only '
                'for matched observation display. Device sample times are unknown. Numerical '
                'replay success is not a hardware safety or closed-loop qualification. Output81 '
                'is retained as separate empirical data and is not simulated by this motor model.')


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('root', type=Path)
    p.add_argument('out', type=Path)
    args = p.parse_args()
    args.out.mkdir()
    report = score(args.root, args.out)
    with (args.out/'RESULT.json').open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
    for row in report['rows']:
        print(row['label'], row['hypothesis'], [(v['name'],
              round(v['actual']['displacement_mrad'], 3), round(v['simulated']['displacement_mrad'], 3),
              round(v['window_increment_RMSE_mrad'], 3), v['fixed100ms_correlation'])
              for v in row['windows']])
