"""Independent AC watchdog process. Only DISABLE output; requires reviewed config."""
import argparse
import json
import os
from pathlib import Path
import signal
import time
from ac_independent_io import Observer,checked_file
from ac_independent_proof import require,fresh
from ac_independent_binding import validate_contract


def load_config(path, private=False):
    p=Path(path);c=json.loads(p.read_text())
    for r in c['software'].values():checked_file(r)
    for name in ('ac_independent_proof.py','ac_independent_exchange.py','ac_independent_binding.py',
                 'ac_independent_io.py','ac_independent_monitor.py','ac_independent_parent.py','ac_raw_capture.py',
                 'trial_contract.py','c26_base.py','c26_contract.py','unloaded_c_proof.py',
                 'unloaded_release_binding.py','withdrawn_target_reply.py',
                 'unloaded_native_envelope.py','broker_identity.py'):
        require(checked_file(c['software'][name]) == Path(__file__).resolve().with_name(name),
                'Runtime source path differs: '+name)
    require(c['raw_reader']==c['software']['ac_raw_capture.py'],'Raw capture source is not bound')
    require('--raw-capture-by-observers'in c['recorder_command'],'Dedicated raw capture mode not selected')
    domain=os.environ.get('ROS_DOMAIN_ID','0')
    if private:
        require(domain==str(c['private_domain']) and 100<=int(domain)<=218 and c['hardware_admission'] is False,
                'Private fixture must use isolated DDS domain')
        require(os.environ.get('ROS_LOCALHOST_ONLY')=='1' and 'LD_PRELOAD'not in os.environ,
                'Private fixture transport environment differs')
        validate_contract(c)
    else:
        require(domain=='0' and c['hardware_admission'] is True,'Hardware admission not present')
        review=json.loads(checked_file(c['execution_review']).read_text())
        require('LD_PRELOAD'not in os.environ,'Global preload forbidden')
        validate_contract(c,review,time.monotonic())
    return c


def run(c, output):
    output=Path(output);require(not output.exists(),'Monitor result already exists')
    obs=Observer(c,'monitor',capture_directory=output.parent/'raw-monitor');p=obs.proof
    pending=b'';sequence=0;last_ping=time.monotonic();ready=False;phase=None
    signaled=[None];events=[];emitted=set();cleanup_errors=[];abort_at=None;last_fd=None;success=False
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda s,f:signaled.__setitem__(0,s))
    os.set_blocking(0,False);os.set_blocking(1,False)

    def emit(kind,**values):
        row=dict(type=kind,time=time.monotonic(),**values);events.append(row)
        data=(json.dumps(row,allow_nan=False)+'\n').encode()
        require(len(data)<=4096 and os.write(1,data)==len(data),'Monitor event pipe unavailable/partial')

    def abort(reason):
        nonlocal abort_at,last_fd
        if abort_at is None:
            abort_at=time.monotonic();cleanup_errors.extend(obs.emergency_stop(reason));last_fd=time.monotonic()
            try:emit('FAILURE',reason=str(reason))
            except Exception:pass

    def phase_available(message):
        kind=message['type']
        if kind=='ARM':return p.capabilities.ready(time.monotonic()) and obs.io_ready(time.monotonic())
        if kind=='A_DISCOVERY':return all(k in p.a.targets and k in p.a.replies for k in (1,2))
        if kind=='C_DISCOVERY':return all(k in p.c26.targets and k in p.c26.replies for k in (1,2))
        if kind=='A_START':return p.a.prepared is not None
        if kind=='C_START':return p.c26.prepared_snapshot is not None
        if kind=='A_OFF':return p.off.axes[1]['matched'] is not None and p.a.operation_proved(2)
        return True

    try:
        while True:
            obs.pump(False);now=time.monotonic()
            if signaled[0] is not None:abort('Monitor signal '+str(signaled[0]))
            if p.failure is not None:abort(p.failure)
            if abort_at is not None:
                if p.finished is not None or now>=abort_at+5.:break
                if now-last_fd>=.05 and not p.off.all_matched():
                    cleanup_errors.extend(obs.emergency_stop(p.failure));last_fd=time.monotonic()
                continue
            require(now<=p.created+48.,'Monitor process48s ceiling')
            if ready:require(now-last_ping<=.2,'Parent heartbeat200ms expired')
            try:data=os.read(0,8192)
            except BlockingIOError:data=None
            if data==b'':raise RuntimeError('Parent pipe EOF')
            if data:pending+=data
            require(len(pending)<=32768,'Parent input capacity')
            while b'\n'in pending:
                line,pending=pending.split(b'\n',1);message=json.loads(line)
                require(type(message['seq']) is int and message['seq']==sequence+1
                        and fresh(message['sent_time'],time.monotonic()),'Parent sequence/clock invalid')
                sequence=message['seq'];last_ping=time.monotonic();kind=message['type']
                if kind=='PING':continue
                if kind=='ABORT':raise RuntimeError('Parent ABORT')
                if kind=='FINISH':
                    require(p.finished is not None and p.a.off_notice is not None,'FINISH before own complete off tail')
                    success=True;break
                require(ready and phase is None,'Phase before READY or concurrent phase')
                phase=message
            if success:break
            if phase is not None:
                require(fresh(phase['phase_sent'],time.monotonic()),'Unproved phase20ms expired')
                if phase_available(phase):
                    p.dispatch('phase',phase['type'],phase['phase_sent'],phase.get('metadata'),time.monotonic())
                    require(p.failure is None,p.failure)
                    emit(phase['type']+'_BOUND',phase_sent=phase['phase_sent'])
                    phase=None
            if not ready and p.fresh_all(now) and obs.io_ready(now):
                require(all(s['phase']==s['status']==0 for s in p.states.values()),'Non-disabled READY')
                ready=True;last_ping=now;emit('READY',boot=p.created)
            if not ready:require(now<=p.created+6.,'Monitor warmup6s expired')
            for kind,condition in [('A_PREPARED',p.a.prepared is not None),('C_PREPARED',p.c26.prepared_snapshot is not None)]:
                if condition and kind not in emitted:emitted.add(kind);emit(kind)
            for a,name in [(3,'C_OFF_OBSERVED'),(1,'A_OFF_OBSERVED')]:
                matched=p.off.axes[a]['matched']
                if matched is not None and name not in emitted and (a == 3 or p.a.operation_proved(2)):
                    emitted.add(name);emit(name,receive_time=matched['receive_time'])
            if p.finished is not None and 'TAIL_COMPLETE'not in emitted:
                emitted.add('TAIL_COMPLETE');emit('TAIL_COMPLETE',finished=p.finished)
    except BaseException as error:
        abort(repr(error))
        end=abort_at+5.
        while time.monotonic()<end and p.finished is None:
            obs.pump(False)
            if time.monotonic()-last_fd>=.05 and not p.off.all_matched():
                cleanup_errors.extend(obs.emergency_stop(p.failure));last_fd=time.monotonic()
    finally:
        try:
            emit('STOP_OBSERVATION_COMPLETE',finished=p.finished,off_failure=p.off.failure,
                 matched={str(a):v['matched'] is not None for a,v in p.off.axes.items()},
                 fresh=p.fresh_all(time.monotonic()))
        except Exception:pass
        report=dict(success=success and p.failure is None and p.finished is not None,
                    proof=p.report(),requests=obs.requests,events=events,cleanup_errors=cleanup_errors,
                    closure=obs.close(),hardware_qualification=False)
        with output.open('x')as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
        try:emit('DONE',success=report['success'])
        except Exception:pass
    return 0 if report['success']else 1


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--config',required=True);ap.add_argument('--output',required=True)
    ap.add_argument('--private',action='store_true');args=ap.parse_args()
    raise SystemExit(run(load_config(args.config,args.private),args.output))
