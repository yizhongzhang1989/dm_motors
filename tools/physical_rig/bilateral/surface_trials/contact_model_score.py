"""Apply the existing six release gates to independently audited model packets."""
import argparse
import csv
import importlib.util
import json
from pathlib import Path

import numpy as np

from contact_model_audit import DT, feedback
from large_release_measure import checked_json
from measure import ref
from moving_windows import METRIC, METRIC_SHA

LIMITS = [.5,.5,.5,.3,.4,3.]


def score(result_path):
    result=checked_json(ref(result_path))
    assert len(result['rows'])==8 and all(r['complete'] for r in result['rows'])
    assert ref(METRIC)['sha256']==METRIC_SHA
    spec=importlib.util.spec_from_file_location('fixed_release_metric',METRIC)
    metric=importlib.util.module_from_spec(spec);spec.loader.exec_module(metric)
    rows=[]
    for row in result['rows']:
        audit=checked_json(row['audit']);raw=audit['sources']['trace.csv.rx.csv']
        assert ref(raw['path'])==raw
        with Path(raw['path']).open() as f:packets=list(csv.DictReader(f))
        samples={a:np.array([(int(r['transport_receive_tick'])*DT,feedback(r['feedback_hex'])[2])
            for r in packets if int(r['axis'])==a]) for a in (1,2,3)}
        # These historical-anchor cases do not cross compact rollover. Constant
        # absolute-anchor offsets cancel under the unchanged detrending method.
        assert all(np.ptp(v[:,1])<.1 for v in samples.values())
        windows={}
        for name,origin in [('firstzero',audit['first_zero']),('Coff',audit['C_off_observed'])]:
            grid=origin+np.arange(2500)/500
            assert all(v[0,0]<=grid[0] and v[-1,0]>=grid[-1] for v in samples.values())
            q={a:np.interp(grid,v[:,0],v[:,1]) for a,v in samples.items()}
            metrics=[metric.metric(v) for v in (q[1],q[2],q[1]-q[2])]
            values=[x['rms_3_80']*1000 for x in metrics]+[
                metrics[2][k]*1000 for k in ('worst_4hz_band_rms_rad','rms_25_38','peak_to_peak')]
            prior=audit['firstzero_5s' if name=='firstzero' else 'coff_5s']['relative']
            assert abs(metrics[2]['peak_to_peak']-prior['peak_to_peak'])<1e-9
            windows[name]=dict(values_mrad=values,limits_mrad=LIMITS,
                passed=all(a<=b for a,b in zip(values,LIMITS)))
        zero_tick=round(audit['first_zero']/DT);tick_motion={}
        for a,v in samples.items():
            ticks=np.rint(v[:,0]/DT).astype(int)
            selected=v[(ticks>=zero_tick-640)&(ticks<zero_tick)]
            delta=float((selected[-1,1]-selected[0,1])*1000)
            tick_motion[str(a)]=dict(samples=len(selected),delta_mrad=delta,
                resolved=abs(delta)>=25/65535*1000-1e-5)
        rows.append(dict(case=row['case'],audit=row['audit'],windows=windows,
            event_relative_time=audit['first_event']['relative_time'],
            original_float_window_motion=audit['all_axes_net_motion_final20ms'],
            integer_tick_window=tick_motion))
    return dict(rows=rows,source=ref(result_path),metric=ref(METRIC),script=ref(__file__),
        firstzero_pass=sum(r['windows']['firstzero']['passed'] for r in rows),
        Coff_pass=sum(r['windows']['Coff']['passed'] for r in rows),
        original_float_motion_pass=sum(r['original_float_window_motion'] for r in rows),
        hardware_admission=False,
        scope='Existing six model release gates only, with historical anchors. '
              'No real surface calibration, ROS timing, hardware or full-goal qualification.')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('result',type=Path);p.add_argument('output',type=Path)
    args=p.parse_args();result=score(args.result);encoded=json.dumps(result,indent=2,allow_nan=False)
    with args.output.open('x') as f:f.write(encoded+'\n')
    print('firstzero',result['firstzero_pass'],'Coff',result['Coff_pass'],'prezero20ms',result['original_float_motion_pass'])
    for row in result['rows']:print(row['case'],row['windows']['firstzero']['values_mrad'])
