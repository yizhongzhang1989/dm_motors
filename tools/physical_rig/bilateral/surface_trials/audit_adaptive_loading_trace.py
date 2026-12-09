"""Independent offline reconstruction of the finite native-P amplitude source.

Matches each source-selected frame/snapshot to an external completion witness.
Witness delivery and source delivery are different clocks/events; no observer
callback is backdated to another process's callback time. This audits source
computation, not physical application, tracking performance or safety truth.
"""
from pathlib import Path
import json,csv,bisect,math

def require(ok,message):
    if not ok:raise ValueError(message)
def decode(b):
    return (((b[0]<<8)|b[1])*25/65535-12.5,((b[2]<<4)|(b[3]>>4))*100/4095-50,
        (((b[3]&15)<<8)|b[4])*500/4095,((b[5]<<4)|(b[6]>>4))*5/4095,
        (((b[6]&15)<<8)|b[7])*20/4095-10)
def effort(b,q,v):
    p,vd,kp,kd,ff=decode(b);return kp*(p-q)+kd*(vd-v)+ff
def encode(t):
    values=[int((t['position']+12.5)/25*65535),int((t['velocity']+50)/100*4095),
        int(t['kp']/500*4095),int(t['kd']/5*4095),int((t['torque']+10)/20*4095)]
    p,v,kp,kd,ff=values
    return [p>>8,p&255,v>>4,((v<<4)|(kp>>8))&255,kp&255,kd>>4,((kd<<4)|(ff>>8))&255,ff&255]
def normalized_witness(row):
    if 'value'not in row:return row
    v=row['value'];c=v['context']
    if not c['present']:return None
    return dict(dispatch=v['dispatch_id'],completed=v['send_completed_steady'],source=c['source_id'],
        token=v['token'],epoch=v['epoch'],publisher=c['publisher_id'],lifecycle=c['lifecycle'],
        source_sequence=c['source_sequence'],source_stamp_ns=c['source_stamp_ns'],accepted=c['accepted_steady'],
        valid_until=c['valid_until_steady'],prepared=c['prepared_steady'],feedback_received=c['feedback_received_steady'],
        feedback_count=c['feedback_count'],native_position=c['feedback_position'],absolute_position=c['feedback_absolute_position'],
        velocity=c['feedback_velocity'],frame=v['frame']['data'],axis=c['motor_id'])

def audit(commands_path,trace_path,witness_path,plan_path,*,require_complete=True):
    commands=[json.loads(l)for l in Path(commands_path).open()];commands=[c for c in commands if c['phase']=='plan']
    trace=[json.loads(l)for l in Path(trace_path).open()]
    plan=[{k:float(v)for k,v in r.items()}for r in csv.DictReader(Path(plan_path).open())];times=[r['time']for r in plan]
    require(commands and len(commands)==len(trace),'one trace per plan publish required')
    require(times[0]==0 and times[-1]==26 and len(times)==13001,'fixed complete base plan required')
    wanted={r[a]['dispatch']for r in trace for a in ('A','C')};witness={}
    for line in Path(witness_path).open():
        row=normalized_witness(json.loads(line))
        if row and row['dispatch']in wanted:
            require(row['dispatch']not in witness,'duplicate external completion');witness[row['dispatch']]=row
    require(set(witness)==wanted,'missing selected external completion')
    exact=('completed','source','token','epoch','publisher','lifecycle','source_sequence','source_stamp_ns',
        'accepted','valid_until','prepared','feedback_received','feedback_count','native_position','absolute_position','velocity','frame')
    state=[[0.,0.]for _ in range(3)];origin=None;previous=None;last=None;history_t=[];history_q=[]
    initial=61*20/4095;amp=initial;old_direction=0;old_learn=False;old_target=0.;peak_error=0.;peak_rate=0.;learn_count=0
    age_peak=0.;delivery_age_peak=0.;effort_peak=0.;proposed_peak=0.;last_dispatch={};identities={};amplitudes=[]
    for i,(command,row)in enumerate(zip(commands,trace)):
        require(command['sequence']==row['sequence'],'source sequence does not match trace')
        require(command['monotonic_before']==row['monotonic_before']and command['monotonic_after']==row['monotonic_after'], 'publish fence mismatch')
        elapsed=row['sample_elapsed'];base=plan[bisect.bisect_right(times,elapsed)-1]
        require(0<=elapsed<26 and command['sample_elapsed']==elapsed,'finite elapsed mismatch')
        require(all(command[k]==base[k]for k in ('position','velocity','kp','kd')),'original position/P/D/V changed')
        require(row['base']==base['torque']and command['torque']==row['requested'],'base or output mismatch')
        now=row['now_ns'];t=now*1e-9
        require(t<=row['monotonic_before']<=row['monotonic_after'],'future source-clock selection')
        require(row['latest_dispatch']>=max(row[a]['dispatch']for a in ('A','C'))and row['latest_delivery']<=now,'latest global event invalid')
        values={}
        for a,axis in [('A',1),('C',3)]:
            r=row[a];w=witness[r['dispatch']]
            require(w['axis']==axis and all(r[k]==w[k]for k in exact),'selected snapshot differs from external witness')
            require(0<r['feedback_received']<=r['prepared']<=r['completed']<=r['delivery']<=now,'snapshot chronology')
            require(0<r['accepted']<=r['prepared']and r['valid_until']>=now,'source context validity')
            require(now-r['feedback_received']<=20000000 and now-r['completed']<=20000000,'stale source input')
            identity=tuple(r[k]for k in ('source','token','epoch','publisher','lifecycle'))
            if a in identities:require(identity==identities[a]and r['dispatch']>=last_dispatch[a],'owner or dispatch changed')
            identities[a]=identity;last_dispatch[a]=r['dispatch']
            if a=='C':require(r['source']==command['source']and r['source_sequence']<command['sequence'],'future or foreign C target')
            u=effort(r['frame'],r['native_position'],r['velocity'])
            require(abs(u)<=.8 and abs(u-r['full_input'])<1e-12,'full encoded effort mismatch')
            values[a]=(r['absolute_position'],u)
            age_peak=max(age_peak,(now-r['feedback_received'])*1e-9);delivery_age_peak=max(delivery_age_peak,(now-r['delivery'])*1e-9);effort_peak=max(effort_peak,abs(u))
        qa,ua=values['A'];qc,uc=values['C']
        if origin is None:origin=(qa,qc)
        current=[qa-origin[0],qc-origin[1],uc-ua]
        if previous is not None:
            require(0<t-last<=.020,'source update interval invalid')
            h=(t-last)/.1;e=math.exp(-h)
            # Analytic matrix propagation, independently expressed from the
            # C++ cascade's in-place form and with the preceding input only.
            state=[[e*x-math.expm1(-h)*v,h*e*x+e*y+(1-(1+h)*e)*v]for(x,y),v in zip(state,previous)]
        aa=(current[0]-2*state[0][0]+state[0][1])/.01;ac=(current[1]-2*state[1][0]+state[1][1])/.01
        raw=state[2][1]-.0029449522510387725*ac+.00321590732034782*aa
        direction=0;since=0.
        for begin,end,d in [(1,5,1),(5,13,-1),(13,21,1),(23,26,1)]:
            if begin<=elapsed<end:direction=d;since=elapsed-begin
        old_amp=amp
        if old_learn and old_direction==direction:
            dt=t-last;change=(old_target-amp)*(1-math.exp(-dt));amp=min(.4,max(0.,amp+min(.04*dt,max(-.04*dt,change))))
        if last is not None:peak_rate=max(peak_rate,abs(amp-old_amp)/(t-last));require(peak_rate<=.04+1e-10,'amplitude rate')
        history_t.append(t);history_q.append((qa,qc));cut=t-.1;k=bisect.bisect_right(history_t,cut)-1;covered=k>=0;da=dc=0.
        if covered:
            fraction=(cut-history_t[k])/(history_t[k+1]-history_t[k]);da=qa-(history_q[k][0]+fraction*(history_q[k+1][0]-history_q[k][0]));dc=qc-(history_q[k][1]+fraction*(history_q[k+1][1]-history_q[k][1]))
        learn=covered and direction!=0 and since>=.5 and abs(base['torque']-direction*initial)<1e-12 and -direction*da>=2*25/65535 and direction*dc>=2*25/65535 and abs(da)<=.010 and abs(dc)<=.010
        target=min(.4,max(0.,direction*raw));requested=base['torque']if amp==initial else base['torque']/initial*amp
        require(row['learning']==learn and row['direction']==direction,'learning permission mismatch')
        for key,value in [('observed_raw',raw),('observed_bounded',min(.4,max(-.4,raw))),('acceleration_a',aa),('acceleration_c',ac),('filtered_drive',state[2][1]),
                          ('amplitude',amp),('requested',requested),('progress_a',da),('progress_c',dc),('learning_target',target)]:
            error=abs(row[key]-value);peak_error=max(peak_error,error);require(error<1e-9,'independent reconstruction mismatch: '+key)
        if elapsed<1.5:require(amp==initial and requested==base['torque'],'initial preload changed')
        proposed=effort(encode(command),row['C']['native_position'],row['C']['velocity'])
        require(abs(proposed)<=.8 and abs(proposed-row['proposed_effort_at_snapshot'])<1e-12,'proposed snapshot effort mismatch')
        proposed_peak=max(proposed_peak,abs(proposed));learn_count+=int(learn);amplitudes.append(amp)
        previous=current;last=t;old_learn=learn;old_direction=direction;old_target=target
    if require_complete:require(commands[-1]['sample_elapsed']>25.99,'full26s source trace required')
    return dict(passed=True,rows=len(trace),learning_rows=learn_count,maximum_reconstruction_error=peak_error,
        maximum_amplitude_rate=peak_rate,amplitude_range=[min(amplitudes),max(amplitudes)],maximum_snapshot_age=age_peak,
        maximum_delivered_snapshot_hold=delivery_age_peak,maximum_full_input_effort=effort_peak,maximum_proposed_effort_at_snapshot=proposed_peak,
        physical_qualification=False)
