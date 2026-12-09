"""Private209 three-axis fixture: C25 apply and restoration after injected failures."""
from pathlib import Path
import argparse,json,os,struct,subprocess,sys,time,traceback
from native_mode4_move import sha,write
from native_mode4_speed_gain import EXPECTED,ORIGINAL,CANDIDATE,READS
from native_mode4_move_proof import require,FD

def run(args):
    require(os.environ.get('ROS_DOMAIN_ID')=='209','Private209 only')
    env=json.loads(args.environment.read_text());require(dict(os.environ)==env,'Private environment changed')
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from can_bus.msg import Frame,Status
    from dm_motor_interfaces.msg import MotorRequest,MotorReply,MotorState,BilateralState
    out=args.output;out.mkdir();root='/speed_gain411_'+str(os.getpid());rclpy.init()
    node=rclpy.create_node('gain_fixture_'+str(os.getpid()),enable_rosout=False,start_parameter_services=False)
    q=lambda n,reliable:QoSProfile(depth=n,reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
    tx=node.create_publisher(Frame,root+'/can/tx_observed',q(8192,False));rx=node.create_publisher(Frame,root+'/can/rx',q(8192,False))
    states={a:node.create_publisher(MotorState,root+'/motor_'+str(a)+'/state',q(4,False))for a in(1,2,3)}
    replies={a:node.create_publisher(MotorReply,root+'/motor_'+str(a)+'/control_result',q(256,True))for a in(1,2,3)}
    bus=node.create_publisher(Status,root+'/can/status',QoSProfile(depth=4,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    legacy=node.create_publisher(BilateralState,root+'/legacy',q(4,False));subs=[]
    values={**EXPECTED,10:1,25:ORIGINAL};ops={};writes=[];bad=[];lost=False
    if args.case=='baseline_changed':values[25]=ORIGINAL+1
    current={};children=[];trace=[];silence_until=0.;last_c_ns=None
    def frame(pub,cid,data):
        ns=time.monotonic_ns();v=Frame(can_id=cid,data=list(data),length=8,received_steady=ns)
        v.header.stamp=node.get_clock().now().to_msg();pub.publish(v);return ns
    def read(rid):
        raw=values[rid];frame(tx,2047,bytes([3,0,51,rid,0,0,0,0]));frame(rx,0,bytes([3,0,51,rid])+struct.pack('<I',raw));return raw
    def control(a,msg):
        nonlocal lost,silence_until
        rep=MotorReply(client_id=msg.client_id,request_id=msg.request_id,kind=msg.kind,success=True)
        try:
            trace.append(dict(at=time.monotonic(),axis=a,kind=msg.kind,operation=msg.operation,write=msg.write,
                addresses=list(msg.addresses),raw_values=list(msg.raw_values),source=msg.client_id))
            if msg.kind==4:pass
            elif msg.kind==2:
                require(msg.operation==2,'Gain fixture rejects all butSTOP');frame(tx,a,FD)
            elif msg.kind==3:
                if args.case=='delayed_feedback':silence_until=time.monotonic()+.03
                require(a==3,'Gain register operation on wrong axis')
                if msg.write:
                    wanted=CANDIDATE if current['action']=='apply'else ORIGINAL
                    require(list(msg.addresses)==[25]and list(msg.raw_values)==[wanted],'Gain write contract')
                    writes.append(dict(action=current['action'],value=wanted,at=time.monotonic()))
                    frame(tx,2047,bytes([3,0,85,25])+struct.pack('<I',wanted))
                    if not(current['action']=='apply'and args.case=='readback_mismatch'):values[25]=wanted
                    frame(rx,0,bytes([3,0,85,25])+struct.pack('<I',wanted));raw=read(25)
                    op=len(ops)+1;ops[op]=(25,raw);rep.operation_ids=[op]
                    if current['action']=='apply'and args.case=='write_reply_lost'and not lost:lost=True;return
                else:
                    require(list(msg.addresses)==list(READS),'Gain read batch changed');ids=[]
                    for rid in READS:
                        op=len(ops)+1;ops[op]=(rid,read(rid));ids.append(op)
                    rep.operation_ids=ids
            elif msg.kind==5:
                rep.address,rep.raw_value=ops[msg.operation_id];rep.state=1;rep.operation_id=msg.operation_id;rep.message='fresh register readback'
            else:raise RuntimeError('Gain fixture received lease/ENABLE/target or unknown API')
        except BaseException as e:bad.append(repr(e));rep.success=False;rep.message=repr(e)
        rep.header.stamp=node.get_clock().now().to_msg();replies[a].publish(rep)
    for a in(1,2,3):subs.append(node.create_subscription(MotorRequest,root+'/motor_'+str(a)+'/control',lambda m,axis=a:control(axis,m),q(256,True)))
    p=None;logs=[];failure=None;results=[]
    try:
        for stage,action in enumerate(('apply','restore')if args.case!='baseline_changed'else('apply',)):
            config=dict(private=True,hardware_admission=False,domain=209,epoch=393,current_release=False,action=action,
                source=root.strip('/')+'_'+action,bus=root+'/can',axes={str(a):root+'/motor_'+str(a)for a in(1,2,3)},
                legacy=root+'/legacy',output=str(out/(action+'-result')),
                environment=dict(path=str(args.environment),sha256=sha(args.environment)),
                pins=[dict(path=str(Path(__file__).with_name(n)),sha256=sha(Path(__file__).with_name(n)))for n in
                      ('native_mode4_speed_gain.py','native_mode4_move.py','native_mode4_move_proof.py')])
            current.update(config);cp=out/(action+'-CONFIG.json');write(cp,config)
            stdout=(out/(action+'.stdout')).open('xb');stderr=(out/(action+'.stderr')).open('xb');logs.extend((stdout,stderr))
            command=[sys.executable,str(Path(__file__).with_name('native_mode4_speed_gain.py')),'--config',str(cp)]
            p=subprocess.Popen(command,stdout=stdout,stderr=stderr,start_new_session=True)
            child=dict(pid=p.pid,start_ticks=Path('/proc',str(p.pid),'stat').read_text().rsplit(')',1)[1].split()[19],command=command)
            children.append(child);write(out/(action+'.spawned.json'),child)
            deadline=time.monotonic()+20.;due=0.;count=0
            while p.poll()is None:
                now=time.monotonic();require(now<deadline,'Gain private child exceeded finite deadline')
                rclpy.spin_once(node,timeout_sec=0.)
                if now>=due:
                    due=now+.002;count+=1
                    for a in(1,2,3):
                        pc=62000;vc=tc=2048
                        if a==3 and now<silence_until and last_c_ns is not None:ns=last_c_ns
                        else:
                            ns=frame(rx,0,bytes([a,pc>>8,pc&255,vc>>4,((vc&15)<<4)|(tc>>8),tc&255,25,25]))
                            if a==3:last_c_ns=ns
                        v=MotorState(motor_id=a,phase=0,status=0,mode=1,ready=True,simulated=True,feedback_fresh=True,
                            feedback_receive_time=ns*1e-9,feedback_count=count,absolute_position=11.2,absolute_position_valid=True,
                            direction=1.,software_offset=0.);v.header.stamp=node.get_clock().now().to_msg();states[a].publish(v)
                    if count%5==0:
                        s=Status(epoch=393,backend='sim',ready=True,endpoint_ready=True,clients=3,client_names=['a','b','c'],
                            client_tokens=['1','2','3'],client_quiet=[True]*3,client_faults=[False]*3,client_rx_ready=[True]*3,
                            heartbeat_sequences=[count]*3,all_quiet=True);s.header.stamp=node.get_clock().now().to_msg();bus.publish(s)
                        v=BilateralState(phase=0,controller_source='bilateral_b38c17e24969a0fc',command_count=10637,stop_confirmed=True)
                        v.header.stamp=node.get_clock().now().to_msg();legacy.publish(v)
                time.sleep(.0001)
            rc=p.wait();stdout.close();stderr.close();require(not Path('/proc',str(p.pid)).exists(),'Gain child remains')
            rr=json.loads((Path(config['output'])/'RESULT.json').read_text())
            expected=(action=='restore'or args.case in('nominal','delayed_feedback'))
            require(rr['passed']==expected and rc==(0 if expected else 1),'Gain fixture outcome mismatch')
            results.append(dict(action=action,returncode=rc,result=str(Path(config['output'])/'RESULT.json'),passed=rr['passed']))
            write(out/(action+'.terminal.json'),dict(**child,returncode=rc,process_absent=True))
        require(not bad,'Unexpected gain fixture requests')
        require(values[25]==(ORIGINAL+1 if args.case=='baseline_changed'else ORIGINAL),'Original gain not retained/restored')
        require(all(v['kind']in(2,3,4,5)and(v['kind']!=2 or v['operation']==2)for v in trace),'Actuation API escaped')
    except BaseException as e:failure=repr(e)
    finally:
        if p and p.poll()is None:
            p.terminate()
            try:p.wait(timeout=2)
            except subprocess.TimeoutExpired:p.kill();p.wait(timeout=2)
        for f in logs:
            if not f.closed:f.close()
        node.destroy_node();rclpy.shutdown()
    result=dict(passed=failure is None,error=failure,case=args.case,results=results,writes=writes,final_values=values,
        children=children,all_children_absent=all(not Path('/proc',str(x['pid'])).exists()for x in children),requests=trace,
        helper_sha256=sha(Path(__file__).with_name('native_mode4_speed_gain.py')),private=True,hardware_admission=False)
    write(out/'RESULT.json',result);print(json.dumps({k:result[k]for k in('passed','case','error','all_children_absent')}),flush=True)
    return 0 if result['passed']else 1

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--environment',type=Path,required=True);ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--case',choices=('nominal','baseline_changed','readback_mismatch','write_reply_lost','delayed_feedback'),required=True)
    raise SystemExit(run(ap.parse_args()))
