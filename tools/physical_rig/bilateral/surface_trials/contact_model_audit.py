"""Independent delivered-packet/command audit of the variable-end model.

This is an offline model auditor, not the real CAN/source-service auditor.
Reconstructs motion from raw feedback and checks the first causal event,
truncated plan, physical command/feedback delays and withdrawal tail.
"""
import argparse
import csv
import importlib.util
import json
import math
import struct
from pathlib import Path

import numpy as np

from contact_release_trigger import MovingUnloadTrigger, Observation, POSITION_BIN
from measure import ref
from moving_windows import METRIC, METRIC_SHA

HZ = 32000
DT = 1/HZ
ZERO = '7fff7ff0000007ff'
ROLLOVER = 25*65536/65535
FD = 'fffffffffffffffd'
FC = 'fffffffffffffffc'


def csvrows(path):
    with Path(path).open() as f:
        return list(csv.DictReader(f))


def feedback(raw):
    b = bytes.fromhex(raw)
    assert len(b) == 8
    return (b[0] & 15, b[0] >> 4, ((b[1]<<8)|b[2])*25/65535-12.5,
            ((b[3]<<4)|(b[4]>>4))*100/4095-50,
            (((b[4]&15)<<8)|b[5])*20/4095-10)


def target(raw):
    b = bytes.fromhex(raw)
    return (((b[0]<<8)|b[1])*25/65535-12.5,
            ((b[2]<<4)|(b[3]>>4))*100/4095-50,
            (((b[3]&15)<<8)|b[4])*500/4095,
            ((b[5]<<4)|(b[6]>>4))*5/4095,
            (((b[6]&15)<<8)|b[7])*20/4095-10)


def is_query(raw, axis):
    return raw == bytes([axis,0,0xcc,0,0,0,0,0]).hex()


def encode(row):
    p = int((float(row['position'])+12.5)*65535/25)
    v = int((float(row['velocity'])+50)*4095/100)
    kp = int(float(row['kp'])*4095/500)
    kd = int(float(row['kd'])*4095/5)
    ff = int((float(row['torque'])+10)*4095/20)
    return bytes([p>>8,p&255,v>>4,((v&15)<<4)|(kp>>8),kp&255,
                  kd>>4,((kd&15)<<4)|(ff>>8),ff&255]).hex()


def audit(case):
    case = Path(case)
    config = json.loads((case/'case.json').read_text())
    summary = json.loads((case/'trace.csv.ac-contact-summary.json').read_text())
    assert summary['protocol_complete'] and summary['stop_confirmed'], 'Incomplete models require failure review'
    event_rows = csvrows(case/'trace.csv.events.csv')
    rx = csvrows(case/'trace.csv.rx.csv')
    delivered = csvrows(case/'trace.csv.motion.csv')
    events = {(int(r['axis']),int(r['sequence'])):r for r in event_rows}
    assert len(events) == len(event_rows)
    reception = {(int(r['axis']),int(r['sequence'])):r for r in rx}
    assert len(reception) == len(rx)
    assert reception.keys() <= events.keys()
    last_raw_tick = max(int(r['application_delivery_tick']) for r in rx)
    pending = [r for key,r in events.items() if key not in reception]
    assert len(pending) <= 3
    for r in pending:
        axis = int(r['axis'])
        assert is_query(r['command_hex'],axis) and feedback(r['feedback_hex'])[1] == 0
        assert int(r['device_sample_tick']) <= last_raw_tick < int(r['application_delivery_tick'])
        assert int(r['application_delivery_tick'])-last_raw_tick <= 32
    crows = [r for r in event_rows if r['axis'] == '3']
    enable = [r for r in crows if r['command_hex'] == FC]
    assert len(enable) == 1
    go_tick = int(enable[0]['send_tick']) + 3072
    go = go_tick*DT
    detector = MovingUnloadTrigger(go,'lower')
    event = None
    samples = {a:[] for a in (1,2,3)}
    last = {}
    absolute = {}
    applied = {a:(0.,0.,0.,0.,0.) for a in samples}
    peak = {a:dict(speed=0.,reported_torque=0.,native_estimate=0.,travel=0.) for a in samples}
    all_positions = {}
    for row in rx:
        axis,seq = int(row['axis']),int(row['sequence'])
        e = events[axis,seq]
        count = int(row['bus_feedback_count'])
        assert row['feedback_hex'] == e['feedback_hex']
        assert int(e['device_sample_tick']) == int(e['send_tick'])+32
        assert int(row['device_sample_tick']) == int(e['device_sample_tick'])
        assert int(row['transport_receive_tick']) == int(row['device_sample_tick'])+32
        assert row['application_delivery_tick'] == row['transport_receive_tick']
        aid,status,q,v,torque = feedback(row['feedback_hex'])
        assert aid == axis and status in (0,1)
        receive = int(row['transport_receive_tick'])*DT
        if axis in last:
            oldseq,oldcount,oldtime,oldnative = last[axis]
            assert seq == oldseq+1 and count == oldcount+1
            same_tick_enable = (axis == 3 and receive == oldtime and receive < go and
                e['command_hex'] == FC and events[axis,oldseq]['command_hex'] == ZERO and
                e['send_tick'] == events[axis,oldseq]['send_tick'])
            assert same_tick_enable or 0 < receive-oldtime < .020
            dq = q-oldnative
            if dq > ROLLOVER/2: dq -= ROLLOVER
            if dq < -ROLLOVER/2: dq += ROLLOVER
            absolute[axis] += dq
        else:
            origin = config['initial_position_'+{1:'a',2:'b',3:'c'}[axis]]
            # Production Bus anchors to float32 RID80, then accumulates compact
            # feedback deltas. Compact rollover is 65536 bins, not 25 rad.
            wrapped = math.fmod(origin+12.5,ROLLOVER)
            if wrapped < 0: wrapped += ROLLOVER
            initial_native = int(wrapped*65535/25)*25/65535-12.5
            absolute[axis] = struct.unpack('<f',struct.pack('<f',origin))[0]+q-initial_native
        last[axis] = seq,count,receive,q
        all_positions[axis,seq] = absolute[axis]
        samples[axis].append((receive,absolute[axis],v,torque,count,status))
        if e['command_hex'] == FD:
            applied[axis] = (0.,0.,0.,0.,0.)
        elif not e['command_hex'].startswith('ffffffffffffff') and not is_query(e['command_hex'],axis):
            applied[axis] = target(e['command_hex'])
        native = 0.
        if status == 1:
            p,vd,kp,kd,ff = applied[axis]
            native = kp*(p-q)+kd*(vd-v)+ff
        origin = config['initial_position_'+{1:'a',2:'b',3:'c'}[axis]]
        for key,value in dict(speed=abs(v),reported_torque=abs(torque),
                              native_estimate=abs(native),travel=abs(absolute[axis]-origin)).items():
            peak[axis][key] = max(peak[axis][key],value)
        assert abs(v) <= .5 and abs(torque) <= .8 and abs(native) <= .8
        assert abs(absolute[axis]-origin) <= .05
    for row in delivered:
        axis,seq = int(row['axis']),int(row['sequence'])
        r = reception[axis,seq]
        assert row['feedback_hex'] == r['feedback_hex'] and int(row['feedback_count']) == int(r['bus_feedback_count'])
        assert float(row['receive_time']) == int(r['transport_receive_tick'])*DT
        assert float(row['host_time']) == int(r['application_delivery_tick'])*DT
        assert abs(float(row['position'])-all_positions[axis,seq]) < 1e-9
        assert row['absolute_valid'] == '1'
        candidate = detector.observe(Observation(axis,int(row['feedback_count']),
            float(row['receive_time']),float(row['host_time']),float(row['position']),True,row['target_active']=='1'))
        if candidate is not None:
            event = candidate
            break
    assert event is not None and event == summary['moving_contact']['event']
    end_tick = round(event['host_time']*HZ)
    assert end_tick*DT == event['host_time']
    zero_rows = [r for r in crows if int(r['send_tick']) >= go_tick and r['command_hex'] == ZERO]
    assert zero_rows
    zero = int(zero_rows[0]['device_sample_tick'])*DT
    assert int(zero_rows[0]['send_tick']) == end_tick
    assert 0 <= zero-event['host_time'] <= .004
    assert int(zero_rows[0]['application_delivery_tick'])*DT <= event['host_time']+.004
    cfd = [r for r in crows if r['command_hex'] == FD]
    assert len(cfd) == 1
    fence,fd = int(cfd[0]['send_tick'])*DT,int(cfd[0]['device_sample_tick'])*DT
    assert fence-zero >= .1-1e-12 and fd <= event['host_time']+.190
    off = int(cfd[0]['application_delivery_tick'])*DT
    assert feedback(cfd[0]['feedback_hex'])[1] == 0 and off-fence <= .050
    plan = csvrows(config['c_native_plan'])
    assert len(plan) == 13001 and ref(config['c_native_plan'])['sha256'] == config['c_native_plan_sha256']
    count = 0
    for row in crows:
        tick = int(row['send_tick'])
        if go_tick <= tick < end_tick:
            assert tick == go_tick+64*count
            assert row['command_hex'] == encode(plan[count])
            count += 1
        if end_tick <= tick < int(cfd[0]['send_tick']):
            assert row['command_hex'] == ZERO
    assert count == (end_tick-go_tick+63)//64
    abfd = [r for r in event_rows if r['axis'] in ('1','2') and r['command_hex'] == FD]
    assert len(abfd) == 2 and {r['axis'] for r in abfd} == {'1','2'}
    stop = min(int(r['send_tick'])*DT for r in abfd)
    assert stop-off >= 5-1e-12
    tail_start = max(int(r['application_delivery_tick'])*DT for r in abfd)
    tail_tick = max(int(r['application_delivery_tick']) for r in abfd)
    assert last_raw_tick-tail_tick >= 2*HZ
    for axis,ss in samples.items():
        assert 0 <= last_raw_tick-round(ss[-1][0]*HZ) < HZ/50
        assert all(row[5] == 0 for row in ss if row[0] >= tail_start)
    before = {}
    for width in (.02,.05,.1,.2):
        axes = {}
        for axis,ss in samples.items():
            rows = [r for r in ss if zero-width <= r[0] < zero]
            assert len(rows) >= 5 and zero-rows[-1][0] < .020
            delta = rows[-1][1]-rows[0][1]
            axes[axis] = dict(samples=len(rows),delta_mrad=delta*1000,
                net_motion_resolved=abs(delta) >= POSITION_BIN-1e-8)
        before[str(width)] = axes
    assert ref(METRIC)['sha256'] == METRIC_SHA
    spec = importlib.util.spec_from_file_location('contact_model_metric',METRIC)
    metric = importlib.util.module_from_spec(spec);spec.loader.exec_module(metric)
    def score(origin):
        times = origin+np.arange(2500)/500
        q = {}
        for axis,ss in samples.items():
            data = np.asarray(ss)
            assert data[0,0] <= times[0] and data[-1,0] >= times[-1]
            q[axis] = np.interp(times,data[:,0],data[:,1])
        return dict(relative=metric.metric(q[1]-q[2]),master=metric.metric(q[1]),
                    common=metric.metric((q[1]+q[2])/2))
    return dict(case=case.name,raw_packets=len(rx),plan_packets=count,first_event=event,
        first_zero=zero,C_fd=fd,C_off_observed=off,AB_stop=stop,raw_peaks=peak,
        prezero_windows=before,firstzero_5s=score(zero),coff_5s=score(off),
        all_axes_net_motion_final20ms=all(r['net_motion_resolved'] for r in before['0.02'].values()),
        sources={name:ref(case/name) for name in ['case.json','trace.csv.events.csv',
            'trace.csv.rx.csv','trace.csv.motion.csv','trace.csv.ac-contact-summary.json']},
        audit=ref(__file__),metric=ref(METRIC),hardware_admission=False,
        scope='Raw simulation packets and event-relative commands only; ROS request/ACK and scheduling are not simulated. '
              'Historical geometry; no real CAN or current-anchor admission. Truth guards remain in the physical fixture.')


if __name__ == '__main__':
    p = argparse.ArgumentParser();p.add_argument('case',type=Path);p.add_argument('output',type=Path)
    args = p.parse_args();result = audit(args.case)
    with args.output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(result['case'], 'prezero20ms',result['all_axes_net_motion_final20ms'],result['firstzero_5s'])
