"""Private DDS fault fixture for the hold parent and independent monitor.

Only domain209, synthetic CAN/State and topic replies. The actual mode4 driver
was separately integrated in session391; this fixture exercises supervision.
"""
from pathlib import Path
import argparse,json,os,signal,struct,subprocess,sys,time
from native_mode4_activation import sha,write
from native_mode4_activation_proof import FD,FC,require


def run(args):
    require(os.environ.get('ROS_DOMAIN_ID')=='209'and os.environ.get('ROS_LOCALHOST_ONLY')=='0','Private domain209 required')
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from can_bus.msg import Frame,Status
    from dm_motor_interfaces.msg import MotorState,MotorRequest,MotorReply,BilateralState
    env=json.loads(args.environment.read_text());require(dict(os.environ)==env,'Private fixture environment mismatch')
    out=args.output;out.mkdir();ns='/mode4_activation393_'+args.case+'_'+str(os.getpid())
    config=dict(private=True,hardware_admission=False,domain=209,epoch=393,
        bus=ns+'/can',axes={str(a):ns+'/motor_'+str(a)for a in(1,2,3)},legacy=ns+'/legacy',
        output=str(out/'parent'),source='mode4_activation393_'+args.case,
        environment=dict(path=str(args.environment),sha256=sha(args.environment)),
        runner_sha256=sha(Path(__file__).with_name('native_mode4_activation.py')),
        pins=[dict(path=str(Path(__file__).with_name(name)),sha256=sha(Path(__file__).with_name(name)))
              for name in('native_mode4_activation.py','native_mode4_activation_proof.py')])
    cp=out/'CONFIG.json';write(cp,config)
    rclpy.init();node=rclpy.create_node('mode4_activation_fake_'+str(os.getpid()),enable_rosout=False,start_parameter_services=False)
    q=lambda depth,reliable:QoSProfile(depth=depth,reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
    tx=node.create_publisher(Frame,config['bus']+'/tx_observed',q(8192,False))
    rx=node.create_publisher(Frame,config['bus']+'/rx',q(8192,False))
    state={a:node.create_publisher(MotorState,config['axes'][str(a)]+'/state',q(4,False))for a in(1,2,3)}
    replies={a:node.create_publisher(MotorReply,config['axes'][str(a)]+'/control_result',q(256,True))for a in(1,2,3)}
    status=node.create_publisher(Status,config['bus']+'/status',QoSProfile(depth=4,reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    legacy=node.create_publisher(BilateralState,config['legacy'],q(4,False))
    enabled=False;enabled_at=None;inhibited=False;mode=1;source='';lease='';qpos={1:2.9534945487976074,2:-334.31494140625,3:11.229619979858398}
    ops={};operation=0;records=[];bad=[];kill_sent=False;child=None;monitor_identity=None;sub=[]
    def frame(pub,can_id,data):
        ns=time.monotonic_ns();m=Frame(can_id=can_id,received_steady=ns,length=8,data=list(data));m.header.stamp=node.get_clock().now().to_msg();pub.publish(m)
        return ns
    def rawread(rid):
        if rid==9:raw=2000
        elif rid==10:raw=mode
        elif rid==32:raw=struct.unpack('<I',struct.pack('<f',40.))[0]
        elif rid==80:raw=struct.unpack('<I',struct.pack('<f',qpos[3]))[0]
        else:raise RuntimeError('Unexpected private register')
        frame(tx,2047,bytes([3,0,51,rid,0,0,0,0]));frame(rx,0,bytes([3,0,51,rid])+struct.pack('<I',raw))
        return raw
    def control(axis,msg):
        nonlocal mode,enabled,enabled_at,source,lease,operation,inhibited
        records.append(dict(at=time.monotonic(),axis=axis,kind=msg.kind,operation=msg.operation,client=msg.client_id,mode=msg.mode))
        rep=MotorReply(client_id=msg.client_id,request_id=msg.request_id,kind=msg.kind,success=True)
        try:
            require(axis==3 or(msg.kind==2 and msg.operation==2),'Unexpected A/B command')
            if msg.kind==4:rep.ready=True;rep.simulated=True;rep.backend='sim'
            elif msg.kind==1:
                if msg.operation==1:lease='fixture_'+msg.client_id;rep.token=lease;rep.remaining=1.
                elif msg.operation==3:lease=''
                else:raise RuntimeError('Unexpected lease operation')
            elif msg.kind==2:
                if msg.operation==4:
                    require(not enabled and msg.mode in(1,4),'Mode change while active')
                    mode=msg.mode;operation+=1
                    frame(tx,2047,bytes([3,0,85,10])+struct.pack('<I',mode));frame(rx,0,bytes([3,0,85,10])+struct.pack('<I',mode))
                    rawread(10);ops[operation]=(10,mode);rep.operation_id=operation
                elif msg.operation==1:
                    require(not enabled and mode==4 and msg.token==lease and lease,'Invalid activation')
                    source=msg.client_id;target=struct.pack('<fHH',qpos[3],2,600)
                    frame(tx,0x303,target);frame(tx,0x303,FC);frame(tx,0x303,target)
                    enabled=True;enabled_at=time.monotonic()
                elif msg.operation==2:
                    frame(tx,axis+(0x300 if axis==3 and mode==4 else 0),FD)
                    if axis==3:enabled=False;source='';inhibited=False
                else:raise RuntimeError('Unexpected operation')
            elif msg.kind==3:
                require(not msg.write and list(msg.addresses)==[9,10,32,80],'Forbidden register request')
                ids=[]
                for rid in msg.addresses:
                    operation+=1;ops[operation]=(rid,rawread(rid));ids.append(operation)
                rep.operation_ids=ids
            elif msg.kind==5:
                rep.address,rep.raw_value=ops[msg.operation_id];rep.state=1;rep.operation_id=msg.operation_id;rep.message='fresh register readback'
            else:raise RuntimeError('Unexpected request kind')
        except BaseException as e:bad.append(repr(e));rep.success=False;rep.message=repr(e)
        rep.header.stamp=node.get_clock().now().to_msg();replies[axis].publish(rep)
    for axis in(1,2,3):sub.append(node.create_subscription(MotorRequest,config['axes'][str(axis)]+'/control',lambda m,a=axis:control(a,m),q(256,True)))
    log=(out/'parent.stdout').open('xb');err=(out/'parent.stderr').open('xb')
    command=[sys.executable,str(Path(__file__).with_name('native_mode4_activation.py')),'--config',str(cp),'--role','parent']
    child=subprocess.Popen(command,stdout=log,stderr=err,start_new_session=True)
    ticks=Path('/proc',str(child.pid),'stat').read_text().rsplit(')',1)[1].split()[19]
    write(out/'parent.spawned.json',dict(pid=child.pid,start_ticks=ticks,command=command))
    boot=time.monotonic();due=boot;count=0;failure=None
    try:
        while time.monotonic()-boot<35.:
            rclpy.spin_once(node,timeout_sec=0.)
            now=time.monotonic()
            if enabled and args.case=='parent_loss'and not kill_sent and now-enabled_at>.02:
                current=Path('/proc',str(child.pid),'stat').read_text().rsplit(')',1)[1].split()[19]
                require(current==ticks and child.poll()is None,'Parent PID identity changed')
                require(Path('/proc',str(child.pid),'cmdline').read_bytes().split(b'\0')[:-1]==[x.encode()for x in command],'Parent argv changed')
                child.kill();kill_sent=True
            if enabled and now-enabled_at>=.12:
                frame(tx,0x303,FD);enabled=False;source='';inhibited=True
            if now>=due:
                due=now+.002;count+=1
                if enabled:frame(tx,0x303,struct.pack('<fHH',qpos[3],2,600))
                for axis in(1,2,3):
                    active=axis==3 and enabled
                    velocity=.207570 if active and args.case=='overspeed'and now-enabled_at>.02 else 0.
                    native=((qpos[axis]+12.5)%25)-12.5;pc=round((native+12.5)*65535/25)
                    vc=round((velocity+50)*4095/100);tc=2048
                    ns=frame(rx,0,bytes([axis|(int(active)<<4),pc>>8,pc&255,vc>>4,((vc&15)<<4)|(tc>>8),tc&255,25,25]))
                    m=MotorState(motor_id=axis,phase=2 if active else 0,status=int(active),mode=mode if axis==3 else 1,
                        ready=True,simulated=True,feedback_fresh=True,feedback_receive_time=ns*1e-9,feedback_count=count,
                        absolute_position=qpos[axis],absolute_position_valid=True,velocity=velocity,torque=0.,direction=1.,software_offset=0.,
                        active_source=source if active else'',lease_remaining=.9 if axis==3 and lease else 0.,
                        output_inhibited=axis==3 and inhibited,error='command publisher timeout'if axis==3 and inhibited else'')
                    m.header.stamp=node.get_clock().now().to_msg();state[axis].publish(m)
                if count%5==0:
                    m=Status(epoch=393,backend='sim',ready=True,endpoint_ready=True,clients=3,
                        client_names=['a','b','c'],client_tokens=['1','2','3'],client_quiet=[True,True,not enabled],
                        client_faults=[False]*3,client_rx_ready=[True]*3,heartbeat_sequences=[count]*3,all_quiet=not enabled)
                    m.header.stamp=node.get_clock().now().to_msg();status.publish(m)
                    old=BilateralState(phase=0,controller_source='bilateral_b38c17e24969a0fc',command_count=10637,stop_confirmed=not enabled)
                    old.header.stamp=node.get_clock().now().to_msg();legacy.publish(old)
            mp=out/'parent/monitor.spawned.json'
            if mp.exists()and monitor_identity is None:monitor_identity=json.loads(mp.read_text())
            monitor_result=out/'parent/monitor/RESULT.json'
            if child.poll()is not None and monitor_result.exists():
                pid=monitor_identity['pid'];proc=Path('/proc',str(pid))
                if not proc.exists():break
                try:dead=proc.joinpath('stat').read_text().rsplit(')',1)[1].split()[0]=='Z'
                except FileNotFoundError:dead=True
                if dead:break
            if child.poll()is not None and monitor_identity is None:break
            time.sleep(.0001)
        require(child.poll()is not None,'Private parent still live at deadline')
        require(not enabled and not bad,'Private fixture not safely closed')
    except BaseException as e:failure=repr(e)
    finally:
        if child.poll()is None:
            child.terminate()
            try:child.wait(timeout=2)
            except subprocess.TimeoutExpired:child.kill();child.wait(timeout=2)
        child.wait();log.close();err.close();node.destroy_node();rclpy.shutdown()
    monitor_result=out/'parent/monitor/RESULT.json';mr=json.loads(monitor_result.read_text())if monitor_result.exists()else None
    parent_result=out/'parent/RESULT.json';pr=json.loads(parent_result.read_text())if parent_result.exists()else None
    passed=failure is None and mr is not None and mr['done'] and not enabled and not bad
    if args.case=='nominal':passed=passed and child.returncode==0 and pr['passed']and pr['restored_mode1']and mr['proof']['failure']is None
    elif args.case=='overspeed':passed=passed and child.returncode==1 and pr is not None and pr['restored_mode1']and any('Measured velocity'in str(v)for v in(mr['proof']['failure'],pr['proof']['failure']))
    else:passed=passed and child.returncode==-9 and kill_sent and mr['stopped']and 'Parent pipe EOF'in mr['proof']['failure']
    controls=[v for v in records if v['client']==config['source']+'_stop']
    passed=passed and all(v['kind']==2 and v['operation']==2 for v in controls)
    result=dict(passed=bool(passed),case=args.case,error=failure,parent_returncode=child.returncode,
        parent_process_absent=not Path('/proc',str(child.pid)).exists(),monitor_identity=monitor_identity,
        monitor_process_absent=monitor_identity is not None and not Path('/proc',str(monitor_identity['pid'])).exists(),
        monitor_stop_calls=controls,records=records,unexpected=bad,runner_sha256=config['runner_sha256'],
        proof_sha256=sha(Path(__file__).with_name('native_mode4_activation_proof.py')),private=True,hardware_admission=False)
    write(out/'RESULT.json',result);print(json.dumps({k:result[k]for k in('passed','case','error','parent_returncode','monitor_process_absent')}),flush=True)
    return 0 if passed else 1


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--environment',type=Path,required=True);ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--case',choices=('nominal','overspeed','parent_loss'),required=True)
    raise SystemExit(run(ap.parse_args()))
