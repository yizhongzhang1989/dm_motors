"""Offline, locally raw-matched A/C stick/slip diagnosis; no hardware admission."""
import argparse
from bisect import bisect_right
import json
from pathlib import Path
import struct

import numpy as np

from ac_independent_actual_audit import mit, ref, rows


def diagnose(trial, output):
    trial, output = Path(trial), Path(output)
    output.mkdir()
    parent = json.loads((trial/'RESULT.json').read_text())
    assert parent['completed'] and parent['proof']['failure'] is None
    start = parent['proof']['c']['plan_started']
    feedback = rows(trial/'data/feedback.jsonl')
    native = rows(trial/'data/observations.jsonl')
    wire = rows(trial/'data/wire.jsonl')
    rx = {r['received_steady']: r for r in wire if r['kind'] == 'RX'}
    tx = {a: sorted((r['received_steady']*1e-9, *mit(r['data_hex']))
                   for r in wire if r['kind'] == 'TX' and r['can_id'] == a
                   and r['length'] == 8 and r['data_hex'][:14] != 'ffffffffffffff')
          for a in (1, 3)}
    results, traces = [], []
    # AC007's third plateau has known interior recorder loss. It is not fitted.
    for lo, hi, direction in ((3., 8., 1), (12., 17., -1)):
        grid = start+lo+np.arange(round((hi-lo)/.002))*.002
        data, coverage = {}, {}
        for axis in (1, 3):
            samples = [r for r in feedback if r['axis'] == axis and
                       start+lo-.05 <= r['receive_time'] <= start+hi+.05]
            obs = [r for r in native if r['axis'] == axis and r['valid'] and
                   start+lo-.05 <= r['rx_steady']*1e-9 <= start+hi+.05]
            ft = np.array([r['receive_time'] for r in samples])
            nt = np.array([r['rx_steady']*1e-9 for r in obs])
            assert ft[0] < grid[0] and ft[-1] > grid[-1]
            assert nt[0] < grid[0]-.02 and nt[-1] > grid[-1]+.02
            assert max(np.diff(ft)) < .020 and max(np.diff(nt)) < .020
            assert all(y['feedback_count'] == x['feedback_count']+1
                       for x, y in zip(samples, samples[1:]))
            effort, ages = [], []
            times = [r[0] for r in tx[axis]]
            for r in samples:
                ns = round(r['receive_time']*1e9)
                raw = next((rx[ns+d] for d in (0, -1, 1) if ns+d in rx), None)
                assert raw is not None, 'Selected diagnostic interval has missing raw feedback'
                assert raw['length'] == 8 and not any(raw[k] for k in ('fd','error','extended','rtr'))
                b = bytes.fromhex(raw['data_hex'])
                assert raw['can_id'] == 0 and b[0] == 0x10+axis
                decoded = (-12.5+(b[1]*256+b[2])*25/65535,
                           -50+(b[3]*16+(b[4]>>4))*100/4095,
                           -10+((b[4]&15)*256+b[5])*20/4095)
                assert all(abs(decoded[i]-r[k]) < 1e-9
                           for i, k in enumerate(('native_position','velocity','torque')))
                i = bisect_right(times, r['receive_time'])-1
                assert i >= 0
                timestamp, _, command = tx[axis][i]
                age = r['receive_time']-timestamp
                assert 0 <= age < .020
                p, v, k, d, ff = command
                effort.append(k*(p-r['native_position'])+d*(v-r['velocity'])+ff)
                ages.append(age)
            for r in obs:
                raw = rx.get(r['rx_steady'])
                assert raw is not None and raw['length'] == 8 and raw['can_id'] == 0
                assert not any(raw[k] for k in ('fd','error','extended','rtr'))
                b = bytes.fromhex(raw['data_hex'])
                assert b[:4] == bytes((axis,0,0x33,80))
                assert struct.unpack('<I', b[4:])[0] == r['raw_value']
                assert struct.unpack('<f', b[4:])[0] == r['native_position']
            nq = np.array([r['native_position'] for r in obs])
            sign = direction if axis == 3 else -direction
            velocity = (np.interp(grid+.02, nt, nq)-np.interp(grid-.02, nt, nq))/.04
            data[axis] = dict(q=np.interp(grid, nt, nq), velocity=sign*velocity,
                              effort=sign*np.interp(grid, ft, effort),
                              reported_effort=sign*np.interp(grid, ft, [r['torque'] for r in samples]))
            coverage[str(axis)] = dict(feedback_samples=len(samples), native_samples=len(obs),
                feedback_max_gap_s=float(max(np.diff(ft))), native_max_gap_s=float(max(np.diff(nt))),
                command_age_max_s=max(ages), raw_matched=True)
        avg_v = (data[1]['velocity']+data[3]['velocity'])/2
        combined = data[1]['effort']+data[3]['effort']
        reported = data[1]['reported_effort']+data[3]['reported_effort']
        regimes = {}
        for name, mask in [('slow', avg_v <= .005), ('sliding', avg_v >= .04)]:
            assert np.count_nonzero(mask) >= 20
            regimes[name] = dict(samples=int(np.count_nonzero(mask)), fraction=float(np.mean(mask)),
                signed_rate_quantiles=np.quantile(avg_v[mask],[.1,.5,.9]).tolist(),
                combined_command_effort_quantiles=np.quantile(combined[mask],[.1,.5,.9]).tolist(),
                combined_reported_effort_quantiles=np.quantile(reported[mask],[.1,.5,.9]).tolist())
        # Separate motion bursts by at least 100ms; this is descriptive only.
        onset = np.flatnonzero((avg_v[1:] >= .04) & (avg_v[:-1] < .04))+1
        selected = []
        for i in onset:
            if not selected or (i-selected[-1])*.002 >= .1:
                selected.append(int(i))
        bursts = []
        for i in selected:
            before = combined[max(0,i-25):i+1]
            after = combined[i:min(len(grid),i+26)]
            bursts.append(dict(time_from_C_start=float(grid[i]-start),
                C_native_position=float(data[3]['q'][i]),
                command_effort_before_peak=float(max(before)),
                command_effort_after_min=float(min(after)),
                command_effort_drop=float(max(before)-min(after))))
        results.append(dict(window=[lo,hi],direction=direction,coverage=coverage,regimes=regimes,
                            bursts=bursts,burst_count=len(bursts)))
        traces.append((grid-start, data, avg_v, combined, reported))
    result = dict(source=ref(__file__),trial=str(trial),plateaus=results,
        physical_qualification=False,hardware_admission=False,
        scope='Only the two explicitly raw-matched windows. P+D+FF is reconstructed from preceding wire commands and reported states; it is not calibrated applied torque or an identified friction law. Native velocity is a centred 40ms finite difference with unknown device sample time. No extrapolation across AC007 recording holes.',
        inputs={p.name:ref(p) for p in (trial/'RESULT.json',trial/'data/feedback.jsonl',
                                      trial/'data/observations.jsonl',trial/'data/wire.jsonl')})
    (output/'RESULT.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(3,2,figsize=(11,8),constrained_layout=True)
    for col,(t,data,v,effort,reported) in enumerate(traces):
        for axis in (1,3):
            sign = (1 if col == 0 else -1)*(1 if axis == 3 else -1)
            axs[0,col].plot(t,sign*(data[axis]['q']-data[axis]['q'][0])*1000,label=str(axis),lw=.8)
        axs[1,col].plot(t,v,lw=.8,label='40ms position derivative')
        axs[2,col].plot(t,effort,lw=.8,label='command proxy')
        axs[2,col].plot(t,reported,lw=.8,label='reported torque sum')
        for row in range(3):
            axs[row,col].grid(alpha=.2);axs[row,col].legend(fontsize=8)
        axs[2,col].set_xlabel('Time from C start (s)')
    axs[0,0].set_ylabel('Aligned travel (mrad)');axs[1,0].set_ylabel('Signed rate (rad/s)')
    axs[2,0].set_ylabel('A+C effort proxy (Nm)')
    fig.suptitle('AC007: two locally raw-matched windows; no friction calibration')
    fig.savefig(output/'stiction.png',dpi=150);plt.close(fig)
    print(json.dumps([dict(window=r['window'],regimes=r['regimes'],burst_count=r['burst_count']) for r in results]))


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('--trial',required=True);ap.add_argument('--output',required=True)
    args = ap.parse_args();diagnose(args.trial,args.output)
