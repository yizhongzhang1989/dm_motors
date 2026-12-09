"""42-second full-rate private DDS acquisition test. No physical motor I/O."""
import argparse
import ast
import csv
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import sys
import time

AB='bilateral_private_record105'; CS='identify_private_C_record105'
FQN='/research_ordinary_k20_001/bilateral_control'


def ref(path):
    p=Path(path).resolve()
    return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def require(value,message):
    if not value:raise RuntimeError(message)


def main(args):
    require(os.environ.get('ROS_DOMAIN_ID')=='214' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
            and 'LD_PRELOAD'not in os.environ,'Private domain214/localhost/no preload required')
    require(ref(args.binary)['sha256']==args.binary_sha,'Load binary changed')
    for line in (args.source/'SOURCE-SHA256.txt').read_text().splitlines():
        digest,name=line.split('  ',1)
        require(ref(args.source/name)['sha256']==digest,'Frozen source changed: '+name)
    sys.path.insert(0,str(args.source))
    spec=importlib.util.spec_from_file_location('load_parent',args.source/'parent_runner.DRAFT.py')
    P=importlib.util.module_from_spec(spec);spec.loader.exec_module(P)
    require(P.ACTUAL_SELECTED is False,'Private fixture needs unadmitted source')
    out=args.output;out.mkdir();data=out/'data';data.mkdir()
    recorder=load=None;error=None;cleanup=[];closed={};ack=None;boot=time.monotonic();injection=None
    try:
        load=P.Child([str(args.binary),'--parent',str(os.getpid()),'--expected',str(out/'expected.csv')],out,'load')
        command=[sys.executable,'-B',str(args.source/'ab_qualified_recorder.py'),'--output',str(data),
                 '--duration','60','--target-source',AB,'--target-axes','1','2','--controller-namespace',FQN,
                 '--controller-source',AB,'--c-target-source',CS]
        if args.dedicated_wire:command+=['--dedicated-wire']
        if args.gc_wrapper:
            require(not args.parent_recorder_command,'GC wrapper is diagnostic, not exact parent command')
            command=[sys.executable,'-B',str(args.gc_wrapper),'--output',str(out/'gc-timing.json'),*command[2:]]
        if args.parent_recorder_command:
            tree=ast.parse((args.source/'parent_runner.DRAFT.py').read_text())
            assignments=[node for node in ast.walk(tree)if isinstance(node,ast.Assign)
                         and len(node.targets)==1 and isinstance(node.targets[0],ast.Name)
                         and node.targets[0].id=='recorder' and isinstance(node.value,ast.Call)
                         and isinstance(node.value.func,ast.Name)and node.value.func.id=='Child']
            require(len(assignments)==1,'Ambiguous exact parent recorder command')
            config=dict(recorder_source=dict(path=str(args.source/'ab_qualified_recorder.py')),
                        controller_source=AB,c_source=CS)
            recorder=eval(compile(ast.Expression(assignments[0].value),'<exact-parent-recorder-command>','eval'),
                          dict(Child=P.Child,sys=sys,c=config,data=data,output=out,CONTROLLER_FQN=FQN))
        else:recorder=P.Child(command,out,'recorder')
        def pump(strict=True):
            load.drain();recorder.drain()
            if strict:
                require(recorder.process.poll()is None and not recorder.eof,'Recorder terminated before FINISH')
                require(load.process.poll()is None or any(r['type']=='LOAD_DONE'for r in load.rows),'Load child exited early')
            time.sleep(.0005)
        def wait(predicate,deadline):
            while not predicate():
                require(time.monotonic()<deadline,'Fixed private load deadline');pump()
            pump()
        wait(lambda:any(r['type']=='READY'for r in recorder.rows),boot+8.)
        ack=P.qualify_recording(recorder,wait)
        P.validate_ack(ack,ack['request_sent'],time.monotonic())
        if args.fault:
            require(args.dedicated_wire,'Raw child faults require dedicated capture')
            from ab_recording_wire import BINARIES
            child_path=Path('/proc')/str(recorder.process.pid)/'task'/str(recorder.process.pid)/'children'
            children=[int(x)for x in child_path.read_text().split()]
            selected={}
            for pid in children:
                executable=Path('/proc')/str(pid)/'exe'
                for kind,(binary,digest) in BINARIES.items():
                    if executable.resolve()==binary.resolve():
                        require(ref(executable)['sha256']==digest,'Unexpected reader binary')
                        selected[kind]=dict(pid=pid,start_ticks=int((Path('/proc')/str(pid)/'stat').read_text().split()[21]),binary=ref(binary))
            require(set(selected)=={'RX','TX'},'Exact recorder raw children absent')
            injection=dict(fault=args.fault,time=time.monotonic(),readers=selected)
            if args.fault=='rx_exit':os.kill(selected['RX']['pid'],signal.SIGKILL)
            else:
                os.kill(recorder.process.pid,signal.SIGSTOP)
                try:time.sleep(.6)
                finally:os.kill(recorder.process.pid,signal.SIGCONT)
            deadline=time.monotonic()+3.
            while recorder.process.poll()is None:
                require(time.monotonic()<deadline,'Recorder did not terminate on failed raw child');pump(False)
            recorder.drain()
        else:wait(lambda:any(r['type']=='LOAD_DONE'for r in load.rows),boot+47.)
    except BaseException as exc:error=repr(exc)
    finally:
        if recorder:
            closed['recorder']=P.reap_child(recorder,'recorder',lambda strict=False:pump(False),cleanup)
        if load:
            try:
                if load.process.poll()is None:
                    load.process.terminate()
                load.process.wait(timeout=2.);load.drain()
                closed['load']=dict(reaped=True,returncode=load.process.returncode)
            except BaseException as exc:cleanup.append(repr(exc))
            cleanup.extend(load.close_files())
    result=dict(source=ref(__file__),runtime=ref(args.source/'SOURCE-SHA256.txt'),binary=ref(args.binary),
                dedicated_wire=args.dedicated_wire,error=error,cleanup_errors=cleanup,children=closed,
                exact_parent_recorder_command=args.parent_recorder_command,
                gc_wrapper=ref(args.gc_wrapper)if args.gc_wrapper else None,
                acknowledgement=ack,injection=injection,private_domain=214,hardware_admission=False,
                scope='Synthetic 42s DDS load with31s AB/C targets and native125Hz traffic. Tests acquisition throughput, not complete parent/monitor graph or physics.')
    try:
        require(error is None,error)
        if args.fault:
            require(all(x=="recorder FINISH: BrokenPipeError(32, 'Broken pipe')"for x in cleanup),'Unexpected cleanup failure')
            result['expected_finish_errors']=list(cleanup)
        else:require(not cleanup,'Cleanup failed')
        saved=json.loads((data/'recorder-result.json').read_text())
        if args.fault:
            require(injection is not None and closed['recorder']['reaped'] and closed['recorder']['returncode']==1,'Recorder fault not retained')
            require(closed['load']['reaped'],'Load not reaped')
            require(not saved['success'] and not saved['qualified'] and 'Raw RX observer exited'in saved['error'],'Wrong recorder failure')
            raw=saved['dedicated_wire_capture']
            require(not raw['success']and set(raw['children'])=={'RX','TX'},'Raw child failure concealed')
            for item in injection['readers'].values():require(not Path('/proc',str(item['pid'])).exists(),'Raw reader leaked')
            require(raw['children']['RX']['returncode']==(-9 if args.fault=='rx_exit'else 1),'Unexpected raw exit')
            if args.fault=='overflow':require('IPC unavailable/overflow'in(out/'recorder.stderr.log').read_text(),'Pipe overflow not reproduced')
            result.update(passed=True,recording=ref(data/'recorder-result.json'),wire_closure=raw)
            (out/'RESULT.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
            print(json.dumps(dict(passed=True,fault=args.fault,recorder_error=saved['error'])),flush=True)
            return 0
        require(all(v['reaped']and v['returncode']==0 for v in closed.values()),'Unclean child exit')
        require(saved['success']and saved['qualified'],'Recorder not qualified')
        require(saved['arm_recording_qualification']==ack,'Qualification changed')
        expected=list(csv.DictReader((out/'expected.csv').open()))
        require(len(expected)==21000,'Incomplete load')
        stamps=[int(r['acquired_ns'])for r in expected]
        require(all(b>a for a,b in zip(stamps,stamps[1:])),'Load time regressed')
        require(41.8<(stamps[-1]-stamps[0])*1e-9<42.2,'Load not real-time42s')
        load_done=next(r for r in load.rows if r['type']=='LOAD_DONE')
        require(load_done['worst_lateness_s']<.020,'Load generator missed20ms schedule bound')
        lo=ack['qualified_at']+.02;hi=stamps[-1]*1e-9-.002
        require(lo<stamps[2000]*1e-9,'Recorder qualified after load began')
        wire=list(map(json.loads,(data/'wire.jsonl').open()))
        observed={k:set()for k in ('RX','TX')};lags={k:[]for k in observed}
        for r in wire:
            key=(r['received_steady'],r['can_id'],r['data_hex'])
            require(key not in observed[r['kind']],'Duplicate raw packet')
            observed[r['kind']].add(key)
            lags[r['kind']].append((r['host_ns']-r['received_steady'])*1e-9)
        required={k:set()for k in observed}
        for row in expected:
            acquired=int(row['acquired_ns'])
            if not lo<=acquired*1e-9<=hi:continue
            native=row['native']=='1';tx_time=rx_time=acquired+10
            positions=(6.223236560821533,-334.29512971210136,7.959645748138428)
            for i,q in enumerate(positions):
                native_q=(q+337.5)%25-12.5;pc=int((native_q+12.5)*65535/25+.5)
                compact=bytes((i+1,pc>>8,pc&255,0x7f,0xf7,0xff,23,22)).hex()
                required['RX'].add((rx_time,0,compact));rx_time+=1
                required['TX'].add((tx_time,i+1,'7fff7ff0000007ff'));tx_time+=1
                if native:
                    payload=bytes((i+1,0,0x33,81 if i==1 else 80,0,0,0,0)).hex()
                    required['TX'].add((tx_time,0x7ff,payload));tx_time+=1
                    required['RX'].add((rx_time,0,payload));rx_time+=1
        missing={k:required[k]-observed[k]for k in required}
        raw=dict(window=[lo,hi],expected={k:len(v)for k,v in required.items()},
                 missing={k:len(v)for k,v in missing.items()},
                 examples={k:sorted(v)[:3]for k,v in missing.items()},
                 max_delivery_lag_s={k:max(v)for k,v in lags.items()},
                 full_window_captured=not any(missing.values()))
        feedback=list(map(json.loads,(data/'feedback.jsonl').open()))
        typed={}
        for a in (1,2,3):
            lane=[r for r in feedback if r['axis']==a and lo<=r['receive_time']<=hi]
            require(len(lane)>15000,'Too few feedback samples')
            require(all(b['feedback_count']==x['feedback_count']+1 for x,b in zip(lane,lane[1:])),'Feedback counter gap')
            typed[str(a)]=dict(count=len(lane),max_gap_s=max(b['receive_time']-x['receive_time']for x,b in zip(lane,lane[1:])))
            require(typed[str(a)]['max_gap_s']<.020,'Typed acquisition gap')
        result.update(raw=raw,typed=typed,recording=ref(data/'recorder-result.json'),load=load_done,
                      capture_passed=raw['full_window_captured'],wire_closure=saved.get('dedicated_wire_capture'))
        if args.expect=='pass':
            require(raw['full_window_captured'],'Raw full-window loss')
            require(max(raw['max_delivery_lag_s'].values())<.020,'Raw callback backlog')
        else:require(not raw['full_window_captured'],'Old recorder did not reproduce raw loss')
        result['passed']=True
    except BaseException as exc:result.update(passed=False,audit_error=repr(exc))
    (out/'RESULT.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:result.get(k)for k in ('passed','error','audit_error','capture_passed','raw')}),flush=True)
    return 0 if result['passed']else 1


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--source',type=Path,required=True)
    ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--binary-sha',required=True)
    ap.add_argument('--output',type=Path,required=True);ap.add_argument('--dedicated-wire',action='store_true')
    ap.add_argument('--expect',choices=('pass','loss'),required=True)
    ap.add_argument('--fault',choices=('rx_exit','overflow'))
    ap.add_argument('--parent-recorder-command',action='store_true')
    ap.add_argument('--gc-wrapper',type=Path)
    raise SystemExit(main(ap.parse_args()))
