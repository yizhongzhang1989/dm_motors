"""Finite dual-producer AC coordinator; no bilateral START or B motion.

Draft until private process tests and a complete execution review are bound.
The normal A stop uses direct FD while its producer still publishes damping.
"""
import argparse
import copy
import json
from pathlib import Path
import signal
import sys
import time
from ac_independent_io import Child,Observer,checked_file
from ac_independent_monitor import load_config
from ac_independent_proof import require
from ac_off_receipt import validate_receipt
from ac_recorder_arm import validate_ack
from post_stop_lifecycle import ReaderWatch


def run(c, config_path, private=False):
    out=Path(c['output']);out.mkdir();(out/'data').mkdir()
    obs=Observer(c,'parent',capture_directory=out/'raw-parent');p=obs.proof
    children={};monitor_events={};sequence=0;last_ping=0.;failure=None;normal=False
    cleanup_errors=[];reaped={};events=[];signaled=[None]
    finish_requested=False
    reader_watch = ReaderWatch() if c.get('post_stop_observer') else None
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda s,f:signaled.__setitem__(0,s))

    def event(kind,**values):events.append(dict(type=kind,time=time.monotonic(),**values))

    def send(kind,**fields):
        nonlocal sequence,last_ping
        sequence+=1;stamp=time.monotonic()
        children['monitor'].send(json.dumps(dict(type=kind,seq=sequence,sent_time=stamp,**fields))+'\n')
        last_ping=stamp;return stamp

    def pump(strict=True):
        obs.pump(False)
        for name,ch in children.items():
            for row in ch.drain():
                value=row['value'];kind=value.get('type')
                if strict and name == 'post_stop':
                    reader_watch.receive(value, time.monotonic_ns())
                if strict:require(kind!='NON_JSON',name+' emitted non-JSON')
                if strict and name=='recorder':
                    require(kind!='ARM_RECORDING_REJECTED','Recorder refused enable: '+str(value))
                if name=='monitor':
                    monitor_events[kind]=value
                    if strict:require(kind!='FAILURE','Independent monitor: '+str(value))
                if strict and name in ('A','C')and kind=='DONE':require(value.get('success')is True,name+' producer failed')
            if strict and name in ('A','C'):
                require(ch.process.poll() is None or ch.milestone('DONE') is not None,
                        name+' producer exited without DONE')
            if strict and name in ('monitor','recorder'):
                require(ch.process.poll() is None and not ch.eof,name+' exited early')
            if strict and name == 'post_stop':
                reader_watch.check(time.monotonic_ns(), ch.process.poll() is None, ch.eof)
        if not finish_requested and 'READY'in monitor_events and children['monitor'].process.poll() is None and time.monotonic()-last_ping>=.05:
            send('PING')
        if strict:
            require(signaled[0]is None and obs.rclpy.ok(),'Parent signal or ROS shutdown')
            require(p.failure is None,p.failure)
            require(time.monotonic()<=p.created+46.,'Parent fixed46s ceiling')

    def wait(predicate,deadline,strict=True):
        while True:
            pump(strict)
            require(time.monotonic()<=deadline,'Fixed parent wait deadline')
            if predicate():return

    def phase(kind,deadline,metadata=None,sent=None):
        stamp=time.monotonic()if sent is None else sent
        p.dispatch('phase',kind,stamp,metadata,time.monotonic());require(p.failure is None,p.failure)
        send(kind,phase_sent=stamp,metadata=metadata)
        wait(lambda:monitor_events.get(kind+'_BOUND',{}).get('phase_sent')==stamp,deadline)
        event(kind,phase_sent=stamp,metadata=metadata)
        return stamp

    def message(axis,kind):return children[axis].milestone(kind)

    try:
        command=[sys.executable,str(checked_file(c['monitor'])),'--config',str(config_path),
                 '--output',str(out/'monitor-result.json')]+(['--private']if private else[])
        children['monitor']=Child(command,out,'monitor')
        # The recorder command is an exact reviewed argv. It must subscribe to
        # both sources and retain all ABC feedback, native80, controls and raw CAN.
        children['recorder']=Child(c['recorder_command'],out,'recorder')
        if reader_watch is not None:
            spec = c['post_stop_observer']
            children['post_stop'] = Child([sys.executable, '-B', str(checked_file(spec['source'])),
                '--config', str(checked_file(spec['config'])), '--output', spec['output']], out, 'post_stop')
        for axis in ('A','C'):
            spec=c['producers'][axis]
            children[axis]=Child([str(checked_file(spec['binary'])),'--plan',str(checked_file(spec['plan'])),
                '--client',c['a_source']if axis=='A'else c['c_source'],
                '--commands',str(out/(axis+'-commands.jsonl')),'--summary',str(out/(axis+'-summary.json')),
                '--required-target-readers','4'],out,axis)
        wait(lambda:'READY'in monitor_events and message('A','READY')and message('C','READY')
             and children['recorder'].milestone('READY')and p.fresh_all(time.monotonic())
             and (reader_watch is None or reader_watch.ready is not None)
             and obs.io_ready(time.monotonic()),p.created+8.)
        for axis,number,proof in [('A',1,p.a),('C',3,p.c26)]:
            ready=message(axis,'READY')
            require(ready['client_id']==p.sources[number]and ready['axes']==[number]
                    and ready['duration']==(31.5 if axis=='A' else 26.)and ready['required_target_readers']==4
                    and ready['reader_counts'][str(number)]['target']>=4,'Producer READY binding')
            for cmd,kind,seq in [('PROBE','PROBED',1),('CHECK','CHECKED',2)]:
                children[axis].send(cmd+'\n')
                check=proof.probe if axis=='A'else proof.probe_proved
                wait(lambda:message(axis,kind)is not None and check(message(axis,kind),seq),p.created+10.)
            phase(axis+'_DISCOVERY',p.created+10.,dict(probe=message(axis,'PROBED'),check=message(axis,'CHECKED')))
        wait(lambda:children['recorder'].milestone('TARGETS_READY') is not None
             and children['recorder'].milestone('C_TARGETS_READY') is not None,p.created+11.)
        cap_sent = time.monotonic()
        cap_deadline = min(cap_sent+2., p.created+11.)
        previous_cap = None
        for axis in (1, 2, 3):
            if previous_cap is not None:
                wait(lambda:time.monotonic()-previous_cap>=.050, cap_deadline)
            request=obs.request_capabilities(axis)
            previous_cap=request['sent']
            # Capability replies contain the full register catalogue. Keep one
            # outstanding query instead of a three-axis reply burst.
            # The original total deadline and source-age checks remain fixed.
            wait(lambda:axis in p.capabilities.pairs, cap_deadline)
            event('CAPABILITY_BOUND',axis=axis,request_id=request['request_id'],
                  sent=request['sent'],deadline=cap_deadline)
        wait(lambda:p.capabilities.ready(time.monotonic()), cap_deadline)
        require(obs.io_ready(time.monotonic()), 'Parent raw readers not ready for ARM')
        if reader_watch is not None:
            watch_sent = time.monotonic_ns()
            children['post_stop'].send(reader_watch.begin(watch_sent))
            wait(lambda: reader_watch.watched is not None,
                 min(watch_sent/1e9+.020, p.created+11.))
            event('POST_STOP_WATCHED', sent_ns=watch_sent, watched_ns=reader_watch.watched)
        recording_sent = time.monotonic()
        children['recorder'].send('QUALIFY '+repr(recording_sent)+'\n')
        wait(lambda:children['recorder'].milestone('ARM_RECORDING_QUALIFIED') is not None,
             min(recording_sent+.2, p.created+11.))
        recording_ack = children['recorder'].milestone('ARM_RECORDING_QUALIFIED')
        validate_ack(recording_ack, recording_sent, time.monotonic())
        event('ARM_RECORDING_QUALIFIED', acknowledgement=recording_ack)
        phase('ARM',p.created+11.)
        validate_ack(recording_ack, recording_sent, time.monotonic())
        # Bind both observers before any ENABLE. Each axis retains its own
        # fixed50ms enable/preparation budget; there is no renewable timeout.
        phase('A_ENABLE',time.monotonic()+.020)
        phase('C_ENABLE',p.a.enable+.040)
        if reader_watch is not None:
            pump()
            reader_watch.admit(time.monotonic_ns())
        obs.operation(1,1);obs.operation(3,1)
        enable_deadline=min(p.a.enable,p.c26.enable_fence)+.050
        wait(lambda:all(p.states[a]['phase']==2 and p.states[a]['status']==1 for a in (1,3)),enable_deadline)
        phase('A_ARM',enable_deadline);phase('C_ARM',enable_deadline)
        children['A'].send('ARM\n');children['C'].send('ARM\n')
        wait(lambda:message('A','ARMED')and message('C','ARMED')and p.a.prepared and p.c26.prepared_snapshot
             and 'A_PREPARED'in monitor_events and 'C_PREPARED'in monitor_events,enable_deadline)
        go={}
        for axis in ('A','C'):
            go[axis]=time.monotonic();children[axis].send('GO\n')
        wait(lambda:message('A','START')and message('C','START'),min(p.a.arm,p.c26.arm_fence)+.05)
        for axis in ('A','C'):
            timing=dict(started=message(axis,'START')['started'],armed=message(axis,'ARMED')['armed'],observed=time.monotonic())
            phase(axis+'_START',min(p.a.arm,p.c26.arm_fence)+.05,timing,go[axis])
        a_disabled=False;notice_sent=None
        while True:
            pump();now=time.monotonic()
            if p.c26.fd_due(now):
                phase('C_FD',p.c26.fd_deadline)
                obs.operation(3,2)
            c_off=p.off.axes[3]['matched'];mon_c=monitor_events.get('C_OFF_OBSERVED')
            if not a_disabled and c_off is not None and mon_c is not None and p.c26.fd_reply is not None:
                stop_after=max(c_off['receive_time'],mon_c['receive_time'])+5.
                if now>=stop_after:
                    phase('A_FD',min(c_off['receive_time'],mon_c['receive_time'])+5.05)
                    obs.operation(1,2);obs.operation(2,2,safety=True);a_disabled=True
            a_off=p.off.axes[1]['matched'];mon_a=monitor_events.get('A_OFF_OBSERVED')
            if a_disabled and notice_sent is None and a_off is not None and mon_a is not None and p.a.operation_proved(2):
                require(a_off['receive_time']==mon_a['receive_time'],'Parent/monitor disagree on first A off acquisition')
                notice_sent=time.monotonic();children['A'].send(f"A_OFF {a_off['receive_time']:.17g}\n")
                event('A_OFF_NOTICE_SENT',sent=notice_sent,receive_time=a_off['receive_time'])
                wait(lambda:message('A','OFF_RECEIVED')is not None,a_off['receive_time']+.020)
                received=validate_receipt(message('A','OFF_RECEIVED'),c['a_source'],notice_sent,
                                          a_off['receive_time'],time.monotonic())
                phase('A_OFF',a_off['receive_time']+.020,
                      dict(receive_time=a_off['receive_time'],producer_received=received),notice_sent)
                # Hardware is already disabled and both observers bound its
                # exact acquisition within20ms. Keep pumping the unchanged2s
                # tail while the producer completes DDS/log finalization.
                wait(lambda:message('A','DONE')is not None,a_off['receive_time']+.300)
                summary=json.loads((out/'A-summary.json').read_text())
                require(summary['success']and summary['off_notice_received']and summary['final_targets_dds_acked']
                        and summary['release_trigger']==a_off['receive_time']and summary['release_received']==received,
                        'Producer final OFF artifact differs from immediate receipt')
            if p.finished is not None and 'TAIL_COMPLETE'in monitor_events:break
        send('FINISH')
        finish_requested=True
        wait(lambda:children['monitor'].milestone('DONE')is not None,time.monotonic()+1.,strict=False)
        require(children['monitor'].milestone('DONE')['success']is True and p.failure is None,'Independent normal completion failed')
        normal=True
    except BaseException as error:
        failure=repr(error);event('FAILURE',reason=failure)
        # DISABLE attempts precede command-pipe, producer and recorder waits.
        cleanup_errors.extend(obs.emergency_stop(failure))
        if 'monitor'in children:
            try:send('ABORT')
            except Exception as e:cleanup_errors.append(repr(e))
        for axis in ('A','C'):
            if axis in children and children[axis].process.poll()is None:
                try:children[axis].send('ABORT\n')
                except Exception as e:cleanup_errors.append(repr(e))
        end=time.monotonic()+5.;last_fd=time.monotonic()
        while time.monotonic()<end and p.finished is None:
            try:pump(False)
            except Exception as e:cleanup_errors.append(repr(e))
            if time.monotonic()-last_fd>=.05 and not p.off.all_matched():
                cleanup_errors.extend(obs.emergency_stop(failure));last_fd=time.monotonic()
    finally:
        for name in ('A','C','monitor','recorder','post_stop'):
            if name in children:
                # Keep the independent recording alive through the monitor's
                # own tail, including an abort during staggered startup.
                if name=='recorder' and children[name].process.poll() is None:
                    try:children[name].send('FINISH\n')
                    except Exception as e:cleanup_errors.append(repr(e))
                # The independent monitor owns its complete5s stop-attempt
                # interval, then closes raw helpers. A parent2s tail cannot
                # justify killing that independent evidence process early.
                # Reliable DDS writers can still be releasing their endpoints
                # after DONE when a reader was SIGSTOPed. Physical STOP and its
                # bounded observation attempt precede this cleanup-only wait.
                try:reaped[name]=children[name].reap(lambda:obs.pump(False),timeout=10. if name=='post_stop' else (6. if name in ('monitor','A','C') else 2.))
                except Exception as e:cleanup_errors.append(name+': '+repr(e))
        proof=p.report();closure=obs.close()
        result=dict(completed=normal and failure is None and not cleanup_errors and not closure['errors']
                    and all(v['returncode']==0 for v in reaped.values())and len(reaped)==(5 if reader_watch else 4),
                    failure=failure,proof=proof,events=events,requests=obs.requests,children=reaped,
                    post_stop_watch=None if reader_watch is None else vars(reader_watch),
                    cleanup_errors=cleanup_errors,closure=closure,raw_audit_required=True,hardware_qualification=False)
        with (out/'RESULT.json').open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    return 0 if result['completed']else 1


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--config',required=True);ap.add_argument('--private',action='store_true')
    args=ap.parse_args();raise SystemExit(run(load_config(args.config,args.private),args.config,args.private))
