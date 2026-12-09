"""Private DDS/IPC timing of the frozen monitor iteration and withdrawal branch.

No physical plant, motor driver, enable action, or real-domain endpoint exists.
This measures local queue scheduling, not full-monitor hardware qualification.
Ordinary callback CPU costs are explicit synthetic inputs. All late cases remain
in the output. The actual 4 ms branch, direct readers and pipe decoder are used.
"""
import argparse
import ast
import copy
import gc
import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS


def extract(source, name, scope):
    nodes = [n for n in ast.walk(ast.parse(source))
             if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name == name]
    if len(nodes) != 1:
        raise ValueError('Unique frozen definition required: '+name)
    exec(compile(ast.fix_missing_locations(ast.Module(body=nodes, type_ignores=[])),
                 '<frozen '+name+'>', 'exec'), scope)
    return scope[name]


def check_environment():
    assert os.environ['ROS_DOMAIN_ID'] == '209'
    assert os.environ['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
    profile = Path(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'])
    assert '127.0.0.1' in profile.read_text()
    assert os.environ.get('ROS_LOCALHOST_ONLY') in ('0','1')


def publisher(connection, parent_fd):
    check_environment()
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from dm_motor_interfaces.msg import MotorReply, MotorRequest, MotorFeedback, MotorOutputPositionObservation
    from can_bus.msg import Frame
    rclpy.init()
    node = Node('priority_private_publisher', enable_rosout=False, start_parameter_services=False)
    reliable = lambda depth: QoSProfile(depth=depth,reliability=ReliabilityPolicy.RELIABLE)
    pubs = {}
    for name, kind in [('reply',MotorReply),('request',MotorRequest),('target',MotorReply),
                       ('ordinary',MotorReply),('native1',MotorOutputPositionObservation),
                       ('native3',MotorOutputPositionObservation),('fb1',MotorFeedback),
                       ('fb2',MotorFeedback),('fb3',MotorFeedback)]:
        pubs[name] = node.create_publisher(kind,'/priority_private/'+name,reliable(4096))
    pubs['rx'] = node.create_publisher(Frame,'/can/main/rx',reliable(4096))
    pubs['tx'] = node.create_publisher(Frame,'/can/main/tx_observed',reliable(4096))
    rows = []
    try:
        due = time.monotonic()+6
        while not all(p.get_subscription_count() >= (2 if k=='reply' else 1) for k,p in pubs.items()):
            if time.monotonic()>due:
                raise RuntimeError('Private subscriber discovery deadline')
            time.sleep(.002)
        connection.send(dict(ready=True,pid=os.getpid()))
        while True:
            command = connection.recv()
            if command is None:
                break
            key = command['key']
            event_ns = time.monotonic_ns()+3_000_000
            next_load = time.monotonic_ns()
            sent = {}
            publication = {}
            pending = ['parent','request','reply','zero']
            delays = dict(parent=command['parent_delay_ns'], request=350000,
                          reply=550000 if not command['late'] else 5500000, zero=1180000)
            while time.monotonic_ns() < event_ns+12_000_000:
                now = time.monotonic_ns()
                for what in list(pending):
                    if now < event_ns+delays[what]:
                        continue
                    before = time.monotonic_ns()
                    if what=='parent':
                        os.write(parent_fd,(json.dumps(dict(type='C_RELEASE',key=key,event_time=event_ns*1e-9))+'\n').encode())
                    elif what=='request':
                        msg=MotorRequest(client_id=key,kind=2,operation=10,request_id=1<<62,valid_for=.05)
                        msg.header.stamp=node.get_clock().now().to_msg()
                        pubs['request'].publish(msg)
                    elif what=='reply':
                        msg=MotorReply(client_id=key,kind=2,request_id=1<<62,success=True,message='Request sent')
                        msg.header.stamp=node.get_clock().now().to_msg()
                        pubs['reply'].publish(msg)
                    else:
                        msg=Frame(can_id=3,length=8,data=list(bytes.fromhex('7fff7ff0000007ff')),
                                  received_steady=time.monotonic_ns())
                        msg.header.stamp=node.get_clock().now().to_msg()
                        pubs['tx'].publish(msg)
                        publication['zero_frame_ns']=msg.received_steady
                    sent[what]=before
                    publication[what+'_finished_ns']=time.monotonic_ns()
                    pending.remove(what)
                if now>=next_load:
                    next_load=now+2_000_000
                    for _ in range(command['burst']):
                        pubs['ordinary'].publish(MotorReply(kind=11))
                    pubs['target'].publish(MotorReply(kind=11))
                    for axis in (1,2,3):
                        pubs['fb'+str(axis)].publish(MotorFeedback(motor_id=axis,receive_time=time.monotonic()))
                    for axis in (1,3):
                        pubs['native'+str(axis)].publish(MotorOutputPositionObservation())
                    for lane in ('rx','tx'):
                        pubs[lane].publish(Frame(can_id=1,length=8,data=[0]*8,received_steady=time.monotonic_ns()))
                time.sleep(.000025)
            assert not pending, pending
            row=dict(key=key,event_ns=event_ns,sent_ns=sent,publication=publication)
            rows.append(row)
            connection.send(row)
        connection.send(dict(finished=True,rows=rows))
    finally:
        os.close(parent_fd)
        node.destroy_node()
        rclpy.shutdown()


def run(args):
    check_environment()
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from dm_motor_interfaces.msg import MotorReply,MotorRequest,MotorFeedback,MotorOutputPositionObservation
    from monitor_parent_priority import prioritize_parent_controls
    from test_monitor_parent_priority import loop_body
    sys.path.insert(0,str(args.template))
    from monitor_feedback_reader import FeedbackReader
    from monitor_loop_pacer import LoopPacer
    from monitor_runtime_trace import RuntimeTrace
    sys.path.insert(0,str(args.pipe_reader.parent))
    from pipe_reader import RawRxPipe

    out=args.output
    out.mkdir()
    original=(args.template/'monitor/stop_monitor.DRAFT.py').read_text()
    sources={'original':original,'priority':prioritize_parent_controls(original)}
    code={k:loop_body(v) for k,v in sources.items()}
    branch_source=(args.template/'moving_unloaded_c_proof.py').read_text()
    advance=extract(branch_source,'_advance_withdrawal',dict(copy=copy,NEUTRAL_DEADLINE=.004))
    drain=extract(original,'bounded_callbacks',{})
    First=extract(original,'FirstNeutralReply',dict(copy=copy,math=__import__('math')))
    Critical=extract(original,'CriticalReplyReader',{})
    reads,writes=os.pipe()
    os.set_blocking(reads,False)
    # fork happens before any DDS node, so no middleware threads are inherited.
    context=mp.get_context('fork')
    parent_conn,child_conn=context.Pipe()
    child=context.Process(target=publisher,args=(child_conn,writes))
    child.start()
    child_conn.close()
    os.close(writes)
    (out/'PUBLISHER-SPAWN.json').write_text(json.dumps(dict(pid=child.pid)))
    rclpy.init()
    nodes=[];executors=[];raw=[];rows=[];problem=None
    old_gc=gc.isenabled()
    gc.disable()
    active={}
    noop=lambda *a,**kw:None
    counter={k:[0] for k in ('source','critical','c_feedback','ab_feedback','main','native')}

    def cost():
        until=time.thread_time_ns()+active.get('cost_ns',0)
        while time.thread_time_ns()<until:
            pass

    def selected_request(message):
        counter['source'][0]+=1
        if not active or message.client_id!=active['key']:
            cost();return
        now=time.monotonic()
        p=active['proof']
        p.neutral_request=dict(client_id=message.client_id,kind=message.kind,operation=message.operation,
            request_id=message.request_id,valid_for=message.valid_for,observed_at=now,
            source_stamp_ns=message.header.stamp.sec*10**9+message.header.stamp.nanosec,
            source_now_ns=clock_node.get_clock().now().nanoseconds)
        advance(p,now)

    def selected_reply(message):
        counter['source'][0]+=1
        if not active or message.client_id!=active['key']:
            cost();return
        now=time.monotonic()
        row={k:getattr(message,k) for k in First.FIELDS if k!='source_stamp_ns'}
        row['operation_ids']=list(row['operation_ids'])
        row['source_stamp_ns']=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        if active['first'].accept(row,now):
            active['proof'].neutral_reply=dict(row,observed_at=now)
            advance(active['proof'],now)

    def critical_receive(message):
        counter['critical'][0]+=1
        if active and message.client_id==active['key'] and message.kind==2 and message.request_id==1<<62:
            selected_reply(message)

    def ordinary(message):
        counter['main'][0]+=1;cost()
    def target(message):
        counter['source'][0]+=1;cost()
    def feedback(message):
        counter['c_feedback' if message.motor_id==3 else 'ab_feedback'][0]+=1;cost()
    def native(message):
        counter['native'][0]+=1;cost()
    def wire(frame,now):
        if active and frame['can_id']==3 and bytes(frame['data']).hex()=='7fff7ff0000007ff':
            p=active['proof']
            if p.zero_candidate is None:
                p.zero_candidate=dict(time=frame['received_steady']*1e-9,observed_at=now,data_hex='7fff7ff0000007ff')
                advance(p,now)

    def make_node(name,specs,adapter=True):
        node=Node('priority_private_'+name,enable_rosout=False,start_parameter_services=False)
        ex=SingleThreadedExecutor();ex.add_node(node);nodes.append(node);executors.append(ex)
        topics=[]
        for topic,kind,callback,reliable in specs:
            topic='/priority_private/'+topic;topics.append(topic)
            node.create_subscription(kind,topic,callback,QoSProfile(depth=4096,
                reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT))
        return node,FeedbackReader(ex,node,topics) if adapter else ex

    try:
        clock_node,main=make_node('ordinary',[('ordinary',MotorReply,ordinary,True)],False)
        _,source=make_node('source',[('request',MotorRequest,selected_request,True),('reply',MotorReply,selected_reply,True),('target',MotorReply,target,True)])
        _,cfb=make_node('cfb',[('fb3',MotorFeedback,feedback,False)])
        _,abfb=make_node('abfb',[('fb1',MotorFeedback,feedback,False),('fb2',MotorFeedback,feedback,False)])
        _,native_reader=make_node('native',[('native1',MotorOutputPositionObservation,native,False),('native3',MotorOutputPositionObservation,native,False)])
        critical_node,_=make_node('critical',[('reply',MotorReply,critical_receive,False)],False)
        critical=Critical();critical.subscription=list(critical_node.subscriptions)[0]
        for binary,digest in ((args.raw_rx,args.raw_rx_sha),(args.raw_tx,args.raw_tx_sha)):
            raw.append(RawRxPipe(str(binary),digest))
        (out/'RAW-SPAWN.json').write_text(json.dumps([dict(pid=x.p.pid)for x in raw]))
        assert parent_conn.poll(7), 'Publisher READY timeout'
        ready=parent_conn.recv();assert ready['ready'],ready
        configs=[dict(burst=b,cost_ns=cost_ns,parent_delay_ns=delay,late=False)
                 for b,cost_ns in ((0,0),(4,80000),(8,150000)) for delay in (200000,1300000,2200000)]
        configs.append(dict(burst=4,cost_ns=80000,parent_delay_ns=200000,late=True))
        for number,config in enumerate(configs):
            for repeat in range(4):
                # Alternate order to avoid always giving one version the first run.
                modes=('original','priority') if repeat%2==0 else ('priority','original')
                for mode in modes:
                    active.clear()
                    # Drain previous case completely before opening a new proof.
                    until=time.monotonic()+.025
                    while time.monotonic()<until:
                        for ex in (critical,source,cfb,abfb,main,native_reader):ex.spin_once(timeout_sec=0.)
                        for reader in raw:reader.drain(noop)
                    key=f'private_{number}_{repeat}_{mode}'
                    p=NS(failure=None,binding=NS(event_time=None,verified=None),zero_candidate=None,
                         neutral_request=None,neutral_reply=None,neutral_first=None,withdrawal_confirmed=None,
                         sources={3:key},_check_withdrawn_target=noop,plan_started=0.,plan_end=1e20,
                         native_latest={1:{'rx_steady':time.monotonic_ns()},3:{'rx_steady':time.monotonic_ns()}})
                    monitor=NS(terminal=None,c26=p,passive_io_ready=True,rx=noop,event=noop)
                    def fail(reason):
                        if p.failure is None:p.failure=reason
                        if monitor.terminal is None:monitor.terminal=time.monotonic()
                    p.fail=fail
                    def parent(row,now):
                        assert row['type']=='C_RELEASE' and row['key']==key
                        p.binding.event_time=row['event_time'];p.binding.verified=dict(verified_at=now)
                        advance(p,now)
                    def tick(now):
                        if p.binding.event_time is not None:
                            advance(p,now)
                            if now>p.binding.event_time+.004 and p.withdrawal_confirmed is None:fail('Original 4ms withdrawal deadline')
                    monitor.parent=parent;monitor.tick=tick
                    monitor.stop=lambda reason,now:fail(reason)
                    monitor.interrupted=lambda sig,now:fail('signal')
                    monitor.parent_eof=lambda now:fail('parent EOF')
                    monitor.c_release=lambda:p.withdrawal_confirmed
                    active.update(key=key,proof=p,first=First(key),cost_ns=config['cost_ns'])
                    trace=RuntimeTrace();pacer=LoopPacer()
                    scope=dict(time=time,monitor=monitor,pending_signal=[None],runtime_trace=trace,
                        raw_rx=raw[0],raw_tx=raw[1],dispatch_wire_tx=wire,bounded_callbacks=drain,
                        critical_executor=critical,source_executor=source,c_feedback_executor=cfb,
                        ab_feedback_executor=abfb,executor=main,native_executor=native_reader,
                        last_native_pump=0.,rclpy=rclpy,buffer=b'',os=os,
                        sys=NS(stdin=NS(fileno=lambda:reads)),json=json,loop_pacer=pacer,
                        passive_observers_ready=lambda *a:True)
                    for prefix in ('critical','source','c_feedback','ab_feedback'):
                        scope[prefix+'_count']=counter[prefix]
                    scope['main_count']=counter['main']
                    started=time.monotonic()
                    parent_conn.send(dict(config,key=key))
                    while p.failure is None and p.withdrawal_confirmed is None:
                        if time.monotonic()-started>.08:
                            fail('Private case 80ms observation timeout');break
                        trace.loop();pacer.begin()
                        exec(code[mode],scope)
                    assert parent_conn.poll(1), 'Publisher case completion timeout'
                    published=parent_conn.recv();assert published['key']==key
                    event=published['event_ns']*1e-9
                    row=dict(mode=mode,config=config,repeat=repeat,publisher=published,
                        confirmation=p.withdrawal_confirmed,failure=p.failure,
                        zero=p.zero_candidate,request=p.neutral_request,reply=p.neutral_reply,
                        binding=vars(p.binding),pacer=pacer.report(),runtime=trace.report())
                    row['confirmed_ms']=None if p.withdrawal_confirmed is None else (p.withdrawal_confirmed['confirmed_at']-event)*1000
                    row['passed_deadline']=p.withdrawal_confirmed is not None and p.failure is None
                    if config['late']:
                        assert not row['passed_deadline'],'Late evidence was incorrectly accepted'
                    rows.append(row)
                    with (out/'cases.jsonl').open('a')as f:f.write(json.dumps(row)+'\n')
                    print(number,repeat,mode,row['passed_deadline'],row['confirmed_ms'],row['failure'],flush=True)
        active.clear()
        parent_conn.send(None);assert parent_conn.poll(2)
        finished=parent_conn.recv();assert finished['finished']
        child.join(2);assert child.exitcode==0
        (out/'PUBLISHER.json').write_text(json.dumps(dict(pid=child.pid,reaped=True,returncode=child.exitcode,ready=ready,finished=finished)))
    except BaseException as error:
        problem=repr(error)
        raise
    finally:
        closed=[reader.close()for reader in raw]
        if child.is_alive():child.terminate();child.join(2)
        if child.is_alive():child.kill();child.join(2)
        (out/'CLEANUP.json').write_text(json.dumps(dict(raw=closed,publisher_pid=child.pid,
            publisher_reaped=not child.is_alive(),publisher_returncode=child.exitcode,error=problem)))
        for ex in executors:ex.shutdown(timeout_sec=0.)
        for node in nodes:node.destroy_node()
        rclpy.shutdown();os.close(reads);parent_conn.close()
        if old_gc:gc.enable()
    summary={mode:dict(cases=sum(r['mode']==mode for r in rows),
        nominal_pass=sum(r['mode']==mode and not r['config']['late'] and r['passed_deadline']for r in rows),
        nominal_total=sum(r['mode']==mode and not r['config']['late']for r in rows),
        late_rejected=sum(r['mode']==mode and r['config']['late'] and not r['passed_deadline']for r in rows))
        for mode in sources}
    ref=lambda p:dict(path=str(p),sha256=hashlib.sha256(Path(p).read_bytes()).hexdigest())
    result=dict(completed=True,cases=len(rows),summary=summary,source=ref(__file__),
        frozen_monitor=ref(args.template/'monitor/stop_monitor.DRAFT.py'),
        actual_proof=ref(args.template/'moving_unloaded_c_proof.py'),pipe_reader=ref(args.pipe_reader),
        case_records=ref(out/'cases.jsonl'),hardware_admission=False,
        scope='Real two-process private DDS, native raw observers/OS pipes, frozen monitor iteration/readers/4ms withdrawal branch. Explicit synthetic callback CPU costs. Parent semantic/physical/target proofs are fixture inputs; not full monitor or hardware qualification.')
    (out/'RESULT.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(summary),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for name in ('template','pipe-reader','raw-rx','raw-tx','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    for name in ('raw-rx-sha','raw-tx-sha'):
        parser.add_argument('--'+name,required=True)
    run(parser.parse_args())
