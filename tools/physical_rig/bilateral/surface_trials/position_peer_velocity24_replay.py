"""Independent saved-input boxcar reconstruction and raw RX selection check."""
import csv
from pathlib import Path
import numpy as np
from slave_progress_replay import ref


def replay(path):
    path=Path(path)
    observed=path.with_name(path.name+'.position-velocity.csv')
    raw=path.with_name(path.name+'.rx.csv')
    rows=list(csv.DictReader(observed.open()))
    feedback=list(csv.DictReader(raw.open()))
    results=[]
    for axis in (1,2):
        r=[x for x in rows if int(x['axis'])==axis]
        f=[x for x in feedback if int(x['axis'])==axis]
        assert len(r)>15000 and len(f)>len(r)
        ticks=np.array([int(x['tick']) for x in r])
        t=np.array([float(x['sample_time']) for x in r])
        q=np.array([float(x['position']) for x in r])
        v=np.array([float(x['reference_velocity']) for x in r])
        midpoint=np.array([float(x['midpoint_velocity']) for x in r])
        assert np.all(np.diff(t)>=0) and max(np.diff(t))<=.020+1e-12
        assert np.all(np.isfinite([t,q,v,midpoint]))
        for i in np.flatnonzero(np.diff(t)==0):assert q[i]==q[i+1] and v[i]==v[i+1]
        delivered=np.array([int(x['application_delivery_tick']) for x in f])
        received=np.array([int(x['transport_receive_tick']) for x in f])
        assert np.all(np.diff(delivered)>=0) and np.all(np.diff(received)>0)
        j=np.searchsorted(delivered,ticks,side='right')-1;assert min(j)>=0
        assert np.all(np.rint(t*32000).astype(int)==received[j])
        data=[bytes.fromhex(x['feedback_hex']) for x in f]
        native=np.array([int.from_bytes(b[1:3],'big')*25./65535-12.5 for b in data])
        unwrapped=np.unwrap(native*2*np.pi/25)*25/(2*np.pi)
        offset=q[0]-unwrapped[j[0]]
        position_error=float(max(abs(q-(unwrapped[j]+offset))))
        assert position_error<1e-9
        decoded=np.array([(((b[3]<<4)|(b[4]>>4))*100./4095-50)+50./4095 for b in data])
        velocity_code_error=float(max(abs(midpoint-np.clip(decoded[j],-50,50))))
        assert velocity_code_error<1e-12
        unique,first=np.unique(t,return_index=True)
        past=np.interp(t-.024,unique,q[first],left=q[0])
        expected=(q-past)/.024
        error=float(max(abs(expected-v)));assert error<1e-9
        results.append(dict(axis=axis,rows=len(r),raw_feedback=len(f),reference_error=error,
                            raw_position_increment_error=position_error,midpoint_code_error=velocity_code_error,
                            first_observation_offset=offset,max_abs_reference=float(max(abs(v)))))
    return dict(passed=True,axes=results,inputs=[ref(observed),ref(raw)],script=ref(__file__),
                scope='Checks latest delivered raw frame selection, relative unwrapped positions with one fixed initial offset, and causal24ms position-window reference. Not physical instantaneous velocity or hardware calibration.')
