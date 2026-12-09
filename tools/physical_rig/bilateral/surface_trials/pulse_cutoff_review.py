"""Saved-only reconstruction of the offline execution-side pulse hypothesis."""
import csv
import math
from pathlib import Path
import numpy as np


def rows(path):
    with Path(path).open() as stream:
        return list(csv.DictReader(stream))


def review_cutoff(folder, cfg, result, encoded, expected, decode):
    lag=cfg['candidate_pulse_cutoff_lag_ticks']
    assert type(lag) is int and 0<=lag<=320
    assert cfg['candidate_delay_profile']=='pulse80_14' and cfg['coupling_integrator']=='discrete_gradient'
    assert cfg.get('host_timing')
    step=1/32000; width=192
    stop=round(result['fd_sent']/step)
    physical_stop=result['failure'] in ('true_speed','true_travel','true_motor_torque')
    loss=result.get('source_loss_brake_started',-1)
    loss=round(loss/step) if loss>=0 else None
    active=lambda t: (t<stop or (t==stop and physical_stop)) and (loss is None or t<loss)
    start=deadline=-1; closed=False; first=None; fallback=-1
    events=[]; kept=[]; rejected=[]

    def service(until):
        nonlocal fallback,closed
        if start>=0 and not closed and deadline+lag<=until and active(deadline+lag):
            fallback=deadline+lag; closed=True
            events.append((fallback,'fallback',-1,deadline))

    for event in expected:
        sent,axis,seq,age=event; tick=round(sent/step)
        service(tick)
        if axis==1 and seq>=100:
            bits,values=decode(encoded[seq]['a_frame'])
            assert bits[2]==0 and abs(values[4])<.21
            high=seq<103 and -cfg['direction']*values[4]>.18
            if high:
                if not closed and start<0:
                    start=tick;deadline=tick+width;first=seq
                    events.append((tick,'arm',seq,deadline))
                if closed or tick>=deadline:
                    rejected.append(event);events.append((tick,'reject',seq,deadline));continue
            elif not closed:
                closed=True;events.append((tick,'low',seq,deadline))
        kept.append(event)
    service(stop)
    events.append((stop,'stop',-1,deadline))
    actual=rows(folder/'pulse-events.csv')
    assert len(actual)==len(events)
    for row,(tick,event,seq,limit) in zip(actual,events):
        assert abs(float(row['time'])-tick*step)<2e-12 and row['event']==event
        assert int(row['source_tick'])==seq and abs(float(row['deadline'])-limit*step)<2e-12
    saved=result['pulse_cutoff']
    assert saved==dict(start=start*step,deadline=deadline*step,fallback=fallback*step,
                       rejected_high=len(rejected),service_lag_ticks=lag,execution_hypothesis_only=True)
    cut=rows(folder/'pulse-cutoff.csv')
    assert len(cut)==int(fallback>=0)
    if cut:
        row=cut[0];assert int(row['axis'])==1 and int(row['source_tick'])==-1
        assert abs(float(row['time'])-fallback*step)<2e-12 and row['source_time']==row['time']
        old,_=decode(encoded[first]['a_frame']);bits,values=decode(row['frame'])
        assert bits[:4]==old[:4] and bits[4]==old[4]+cfg['direction']*35
        delay=cfg.get('a_feedback_delay_ticks',cfg['feedback_delay_ticks'])
        sample=((fallback-delay)//64)*64
        assert abs(float(row['feedback_sample'])-sample*step)<2e-12
        assert abs(float(row['feedback_arrived'])-(sample+delay)*step)<2e-12
        assert 0<=(fallback-sample-delay)*step<.020
        trace=np.atleast_1d(np.genfromtxt(folder/'trace.csv',delimiter=',',names=True))
        point=trace[np.abs(trace['time']-sample*step)<1e-12];assert len(point)==1
        q=(math.floor((float(point[0]['qa'])+12.5)/25*65535)*25/65535)-12.5
        v=(math.floor((float(point[0]['va'])+50)/100*4095)*100/4095)-50
        assert abs(float(row['q'])-q)<2e-12 and abs(float(row['v'])-v)<2e-12
        full=values[3]*(values[1]-v)+values[4]
        assert abs(full-float(row['full']))<2e-12 and abs(full)<=.8
        row['cutoff']=True
    report=dict(execution_hypothesis_only=True,planned_width_ms=6.,service_lag_ms=lag/32,
                rejected_high=len(rejected),fallback_sent=fallback>=0,
                fallback_after_first_high_ms=(fallback-start)/32 if fallback>=0 else None,
                motor_transit_ms=cfg.get('a_command_delay_ticks',cfg['command_delay_ticks'])/32,
                hardware_admission=False)
    return kept,cut,report
