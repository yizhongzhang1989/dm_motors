"""Private DDS fault fixture for the finite MOVE parent and independent monitor.

Only domain209, synthetic CAN/State and topic replies. The actual mode4 driver
was separately integrated in session391; this fixture exercises supervision.
"""
from pathlib import Path
import argparse,copy,gzip,json,os,signal,struct,subprocess,sys,time,traceback
from native_mode4_move import sha,write
from native_mode4_move_proof import FD,FC,require


def run(args):
    require(os.environ.get('ROS_DOMAIN_ID')=='209'and os.environ.get('ROS_LOCALHOST_ONLY')=='0','Private domain209 required')
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from can_bus.msg import Frame,Status
    from dm_motor_interfaces.msg import MotorState,MotorRequest,MotorReply,BilateralState,MotorTaskEvent,MotorSetpoint,MotorOutputPositionObservation,MotorFeedback
    env=json.loads(args.environment.read_text());require(dict(os.environ)==env,'Private fixture environment mismatch')
    out=args.output;out.mkdir();ns='/mode4_move397_'+args.case+'_'+str(os.getpid())
    release=args.case.startswith('release_')
    require(not args.joint_damping or(release and args.integral_zero and not args.slow_move
        and not args.velocity_comparison and not args.endpoint_dwell),'Joint fixture requires short KI=0 release')
    require(args.joint_damping or args.a_native_damping==1,'A damping requires joint fixture')
    require(not args.moving_release or(args.joint_damping and args.a_native_damping==3),'Moving release requires D3 joint fixture')
    require(not args.witnessed_release or(args.joint_damping and args.a_native_damping==3 and not args.moving_release),'Witnessed fixture requires separate D3 joint profile')
    require(not args.speed_proportional or args.witnessed_release,'Speed gain fixture requires witnessed profile')
    require(not args.speed_gain_fault or args.speed_proportional,'Speed gain fault requires selected comparison')
    require(args.case!='release_startup_raw_delay'or args.witnessed_release,'Startup delay case requires native feedback profile')
    require(args.case!='release_wire_freeze'or args.moving_release or args.witnessed_release,'Wire-freeze fixture requires moving release')
    from native_a_damping_proof import damping_profile
    a_profile=damping_profile(args.a_native_damping)
    duration=.85 if args.witnessed_release else(3.2 if args.slow_move else 1.2)
    require(not args.slow_move or release,'Slow fixture requires bounded release')
    release_fault=args.case.removeprefix('release_')if args.case in('release_source_loss','release_unobserved','release_stale',
        'release_duplicate','release_zero','release_rebound','release_endpoint','release_foreign','release_held')else None
    config=dict(private=True,hardware_admission=False,domain=209,epoch=393,
        move_duration=duration,
        integral_comparison=args.integral_zero,
        speed_proportional_comparison=args.speed_proportional,
        endpoint_dwell=args.endpoint_dwell,
        velocity_comparison=args.velocity_comparison,
        joint_damping=args.joint_damping,a_native_damping=args.a_native_damping,moving_release=args.moving_release,witnessed_release=args.witnessed_release,private_a_fault=args.a_fault,
        current_release=release,private_release_fault=release_fault,
        source_probe_only=args.case in('source_probe','source_retry','source_late'),source_canary_fault=args.case=='source_unobserved',
        source_canary_drop_count=2 if args.case=='source_retry'else(1 if args.case=='source_late'else 0),
        mode_probe_only=args.case=='mode_probe',
        bus=ns+'/can',axes={str(a):ns+'/motor_'+str(a)for a in(1,2,3)},legacy=ns+'/legacy',
        output=str(out/'parent'),source='mode4_move397_'+args.case,
        environment=dict(path=str(args.environment),sha256=sha(args.environment)),
        runner_sha256=sha(Path(__file__).with_name('native_mode4_move.py')),
        pins=[dict(path=str(Path(__file__).with_name(name)),sha256=sha(Path(__file__).with_name(name)))
              for name in('native_mode4_move.py','native_mode4_move_proof.py','native_mode4_release_proof.py','native_mode4_release_plan.py',
                          'native_a_damping_proof.py','native_ac_damped_release_proof.py','native_witnessed_release_proof.py',
                          'native_motion_feedback.py','native_mode4_motion_release_plan.py','saved_unloaded_moving_release.py')])
    if args.speed_proportional:
        config['pins'] += [dict(path=str(Path(__file__).with_name(name)),sha256=sha(Path(__file__).with_name(name)))
                           for name in('native_speed_gain_witness.py','native_mode4_speed_gain.py')]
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
    task_events=node.create_publisher(MotorTaskEvent,config['axes']['3']+'/task_events',q(256,True))
    output81=node.create_publisher(MotorOutputPositionObservation,config['axes']['3']+'/output_position_observation',q(256,False))
    native_feedback={a:node.create_publisher(MotorFeedback,config['axes'][str(a)]+'/feedback',q(4096,True))for a in(1,3)}if args.witnessed_release else{}
    output_id=0;output_epoch=0;output_task=None;output_due=0.
    late_pub=node.create_publisher(MotorRequest,config['axes']['3']+'/control',q(4,True))if args.case=='source_late'else None
    late_requests=[];late_once=False
    enabled=False;enabled_at=None;inhibited=False;mode=1;source='';lease='';qpos={1:2.9534945487976074,2:-334.31494140625,3:11.229619979858398}
    initial_positions=dict(qpos)
    fixed_offsets={a:qpos[a]-(-12.5+round((qpos[a]+12.5)*65535/25)*25/65535)for a in(1,3)}
    ops={};operation=0;records=[];bad=[];kill_sent=False;child=None;monitor_identity=None;sub=[]
    task=None;commanded_q=qpos[3];commanded_v=0.;task_started=None
    mode_started=None;mode_operation=None;maintenance_cancelled=False;last_c_ns=None;off_at=None
    stream_last=None;stream_first=None;stream_held=False;stream_sequence=0;current_code=600;stream_records=[];deferred_rx=[]
    a_enabled=False;a_source='';a_last=None;a_seq=0;a_records=[]
    startup_raw_release=None;startup_suppressed=0
    def frame(pub,can_id,data):
        nonlocal startup_suppressed
        ns=time.monotonic_ns();m=Frame(can_id=can_id,received_steady=ns,length=8,data=list(data));m.header.stamp=node.get_clock().now().to_msg()
        if(args.case=='release_startup_raw_delay'and pub is rx and can_id==0 and data[0]in(1,2,3)
           and not(data[1]==0 and data[2]in(51,85))
           and(startup_raw_release is None or ns*1e-9<startup_raw_release)):
            startup_suppressed+=1;return ns
        deferred=(pub is rx and can_id==0 and data[0]==3 and off_at is not None and not maintenance_cancelled
                  and args.case in('release_state_first','release_state_missing'))
        if deferred:
            if args.case=='release_state_first':deferred_rx.append((time.monotonic()+.005,m))
        elif pub is rx and can_id==0 and data[0]==3 and deferred_rx:
            deferred_rx.append((time.monotonic()+.005,m))
        else:pub.publish(m)
        return ns
    def rawread(rid):
        if rid==9:raw=2000
        elif rid==10:raw=mode
        elif rid==25:
            from native_mode4_speed_gain import CANDIDATE,ORIGINAL
            raw=ORIGINAL if args.speed_gain_fault=='wrong'else CANDIDATE
        elif rid==26:raw=990057071 if args.integral_fault=='wrong'else 0
        elif rid==32:raw=struct.unpack('<I',struct.pack('<f',40.))[0]
        elif rid==80:raw=struct.unpack('<I',struct.pack('<f',qpos[3]))[0]
        else:raise RuntimeError('Unexpected private register')
        frame(tx,2047,bytes([3,0,51,rid,0,0,0,0]))
        if not((rid==26 and args.integral_fault=='missing')or(rid==25 and args.speed_gain_fault=='missing')):frame(rx,0,bytes([3,0,51,rid])+struct.pack('<I',raw))
        return raw
    def finish_task(success,message):
        nonlocal task
        if task is None:return
        event=MotorTaskEvent(client_id=task['source'],task_id=task['id'],state=2 if success else 3)
        event.result.success=success;event.result.message=message;event.result.final_position=qpos[3]
        event.header.stamp=node.get_clock().now().to_msg();task_events.publish(event);task=None
    def control(axis,msg):
        nonlocal mode,enabled,enabled_at,source,lease,operation,inhibited,task,task_started,commanded_q,commanded_v
        nonlocal mode_started,mode_operation,maintenance_cancelled,off_at,late_once,stream_last
        nonlocal a_enabled,a_source,a_last
        records.append(dict(at=time.monotonic(),axis=axis,kind=msg.kind,operation=msg.operation,client=msg.client_id,mode=msg.mode))
        rep=MotorReply(client_id=msg.client_id,request_id=msg.request_id,kind=msg.kind,success=True)
        try:
            joint_a=args.joint_damping and axis==1 and msg.kind==2 and msg.operation==1
            require(axis==3 or(msg.kind==2 and msg.operation==2)or joint_a,'Unexpected A/B command')
            if joint_a:
                require(not a_enabled and not msg.token,'Invalid A activation')
                import native_a_damping_proof as a
                frame(tx,1,a.ZERO);frame(tx,1,FC);a_enabled=True;a_source=msg.client_id
            elif msg.kind==4:
                rep.ready=True;rep.simulated=True;rep.backend='sim'
                if args.case=='source_late'and msg.token and not late_once:
                    late_once=True;late_requests.append((time.monotonic()+.15,copy.deepcopy(msg)))
            elif msg.kind==1:
                if msg.operation==1:lease='fixture_'+msg.client_id;rep.token=lease;rep.remaining=1.
                elif msg.operation==3:lease=''
                else:raise RuntimeError('Unexpected lease operation')
            elif msg.kind==2:
                if msg.operation==4:
                    require(not enabled and msg.mode in(1,4),'Mode change while active')
                    mode=msg.mode;operation+=1
                    mode_started=time.monotonic();mode_operation=operation;maintenance_cancelled=False
                    frame(tx,2047,bytes([3,0,85,10])+struct.pack('<I',mode));frame(rx,0,bytes([3,0,85,10])+struct.pack('<I',mode))
                    rawread(10);ops[operation]=(10,mode);rep.operation_id=operation
                elif msg.operation==1:
                    require(not enabled and mode==4 and msg.token==lease and lease,'Invalid activation')
                    source=msg.client_id;target=struct.pack('<fHH',qpos[3],2,600)
                    frame(tx,0x303,target);frame(tx,0x303,FC);frame(tx,0x303,target)
                    enabled=True;enabled_at=time.monotonic()
                elif msg.operation==2:
                    frame(tx,axis+(0x300 if axis==3 and mode==4 else 0),FD)
                    if axis==1:a_enabled=False;a_source='';a_last=None
                    if axis==3:
                        maintenance_cancelled=True
                        if enabled:off_at=time.monotonic()
                        finish_task(False,'STOP requested');enabled=False;source='';inhibited=False
                        stream_last=None
                else:raise RuntimeError('Unexpected operation')
            elif msg.kind==7:
                require(task is None and enabled and mode==4 and msg.token==lease,'Invalid finite task state')
                g=msg.task
                require(g.kind==1 and g.duration==duration and g.max_velocity==(.04 if args.witnessed_release else .01) and g.max_acceleration==(.25 if args.witnessed_release else .05)
                    and g.settling_time==.1 and g.tolerance==.0008,'Unexpected MOVE shape')
                require(g.target.mode==4 and g.target.velocity_limit==(.04 if args.witnessed_release else .02) and g.target.current_ratio==.06
                    and abs(g.target.position-qpos[3]-(.012 if args.witnessed_release else .005))<1e-8,'Unexpected MOVE endpoint/limits')
                task_started=time.monotonic();task=dict(id=msg.request_id,source=msg.client_id,start=task_started,
                    start_q=qpos[3],end_q=g.target.position,duration=g.duration)
            elif msg.kind==3:
                require(not msg.write and list(msg.addresses)==([9,10,25,26,32,80]if args.speed_proportional else([9,10,26,32,80]if args.integral_zero else[9,10,32,80])),'Forbidden register request')
                ids=[]
                for rid in msg.addresses:
                    operation+=1;ops[operation]=(rid,rawread(rid));ids.append(operation)
                rep.operation_ids=ids
            elif msg.kind==5:
                rep.address,rep.raw_value=ops[msg.operation_id];rep.state=1;rep.operation_id=msg.operation_id;rep.message='fresh register readback'
                if msg.operation_id==mode_operation and(time.monotonic()-mode_started<.03 or
                        (args.case=='maintenance_stuck'and mode==4 and not maintenance_cancelled)):rep.state=0
            else:raise RuntimeError('Unexpected request kind')
        except BaseException as e:bad.append(repr(e));rep.success=False;rep.message=repr(e)
        rep.header.stamp=node.get_clock().now().to_msg();replies[axis].publish(rep)
    for axis in(1,2,3):sub.append(node.create_subscription(MotorRequest,config['axes'][str(axis)]+'/control',lambda m,a=axis:control(a,m),q(256,True)))
    def setpoint(msg):
        nonlocal stream_last,stream_first,stream_held,stream_sequence,current_code,commanded_q,commanded_v
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        age=(node.get_clock().now().nanoseconds-stamp)*1e-9
        stream_records.append(dict(at=time.monotonic(),sequence=msg.sequence,age=age,client=msg.client_id,
            position=msg.target.position,current_ratio=msg.target.current_ratio,held=msg.hold_until_lease_expiry))
        if not(enabled and msg.client_id==source and msg.token==lease and msg.sequence>stream_sequence
                and 0<=age<msg.valid_for and 0<msg.target.current_ratio<=.06):return
        if task is not None:finish_task(False,'Superseded by a newer manual target')
        stream_last=time.monotonic()-age
        if stream_first is None:stream_first=stream_last
        stream_held=msg.hold_until_lease_expiry;stream_sequence=msg.sequence
        current_code=int(msg.target.current_ratio*10000);commanded_q=msg.target.position;commanded_v=0.
        qpos[3]=commanded_q
    if release:sub.append(node.create_subscription(MotorSetpoint,config['axes']['3']+'/setpoint',setpoint,q(256,False)))
    def a_setpoint(msg):
        nonlocal a_last,a_seq
        from rosidl_runtime_py.convert import message_to_ordereddict
        age=(node.get_clock().now().nanoseconds-(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))*1e-9
        a_records.append(dict(at=time.monotonic(),sequence=msg.sequence,age=age,target=message_to_ordereddict(msg.target)))
        if not(a_enabled and msg.client_id==a_source and not msg.token and msg.request_id==0 and msg.sequence>a_seq
            and msg.valid_for==.03 and 0<=age<.03 and not msg.hold_until_lease_expiry and message_to_ordereddict(msg.target)==a_profile['target']):return
        a_last=time.monotonic()-age;a_seq=msg.sequence
    if args.joint_damping:sub.append(node.create_subscription(MotorSetpoint,config['axes']['1']+'/setpoint',a_setpoint,q(256,False)))
    log=(out/'parent.stdout').open('xb');err=(out/'parent.stderr').open('xb')
    command=[sys.executable,str(Path(__file__).with_name('native_mode4_move.py')),'--config',str(cp),'--role','parent']
    child=subprocess.Popen(command,stdout=log,stderr=err,start_new_session=True)
    ticks=Path('/proc',str(child.pid),'stat').read_text().rsplit(')',1)[1].split()[19]
    write(out/'parent.spawned.json',dict(pid=child.pid,start_ticks=ticks,command=command))
    boot=time.monotonic();due=boot;count=0;failure=None
    try:
        while time.monotonic()-boot<35.:
            rclpy.spin_once(node,timeout_sec=0.)
            now=time.monotonic()
            if(args.case=='release_startup_raw_delay'and startup_raw_release is None
               and all(p.get_subscription_count()>0 for p in native_feedback.values())):
                startup_raw_release=now+.75
            for when,msg in list(deferred_rx):
                if now>=when:rx.publish(msg);deferred_rx.remove((when,msg))
            for when,msg in list(late_requests):
                if now>=when:late_pub.publish(msg);late_requests.remove((when,msg))
            if enabled and args.case=='parent_loss'and not kill_sent and now-enabled_at>.02:
                current=Path('/proc',str(child.pid),'stat').read_text().rsplit(')',1)[1].split()[19]
                require(current==ticks and child.poll()is None,'Parent PID identity changed')
                require(Path('/proc',str(child.pid),'cmdline').read_bytes().split(b'\0')[:-1]==[x.encode()for x in command],'Parent argv changed')
                child.kill();kill_sent=True
            if enabled and args.case=='release_parent_loss'and stream_first is not None and now-stream_first>.03 and not kill_sent:
                require(Path('/proc',str(child.pid),'stat').read_text().rsplit(')',1)[1].split()[19]==ticks,'Parent identity changed')
                require(Path('/proc',str(child.pid),'cmdline').read_bytes().split(b'\0')[:-1]==[x.encode()for x in command],'Parent argv changed')
                child.kill();kill_sent=True
            if args.a_fault=='monitor_loss' and enabled and a_enabled and monitor_identity is not None and not kill_sent:
                pid=monitor_identity['pid'];proc=Path('/proc',str(pid))
                require(proc.joinpath('stat').read_text().rsplit(')',1)[1].split()[19]==monitor_identity['start_ticks'],'Monitor identity changed')
                require(proc.joinpath('cmdline').read_bytes().split(b'\0')[:-1]==[x.encode()for x in monitor_identity['command']],'Monitor argv changed')
                os.kill(pid,signal.SIGKILL);kill_sent=True
            if enabled and stream_last is not None and not stream_held and now-stream_last>=.03:
                frame(tx,0x303,FD);enabled=False;source='';inhibited=True;off_at=now
            if enabled and task is None and stream_last is None and now-enabled_at>=.12:
                frame(tx,0x303,FD);enabled=False;source='';inhibited=True
            if now>=due:
                due=now+.002;count+=1
                if task is not None:
                    elapsed=now-task['start'];u=min(1.,max(0.,elapsed/(duration-.1)))
                    commanded_q=task['start_q']+(task['end_q']-task['start_q'])*u**3*(10+u*(-15+6*u))
                    commanded_v=(task['end_q']-task['start_q'])*30*u*u*(1-u)**2/(duration-.1)
                    if args.case!='tracking_miss':qpos[3]=commanded_q
                    if elapsed>=duration:
                        frame(tx,0x303,FD);enabled=False;source='';off_at=now
                        finish_task(args.case!='tracking_miss','Task completed; disabled feedback confirmed'if args.case!='tracking_miss'
                            else'Task exceeded final tracking tolerance/settling requirement: fixture; disabled')
                    elif count%25==0:
                        event=MotorTaskEvent(client_id=task['source'],task_id=task['id'],state=1)
                        event.feedback.elapsed=elapsed;event.feedback.progress=elapsed/1.2
                        event.feedback.position_error=commanded_q-qpos[3];event.feedback.phase=2
                        event.header.stamp=node.get_clock().now().to_msg();task_events.publish(event)
                elif enabled:commanded_q=qpos[3];commanded_v=0.
                if enabled:
                    sent_q=stream_records[0]['position']if args.case=='release_wire_freeze'and stream_sequence>=2 else commanded_q
                    frame(tx,0x303,struct.pack('<fHH',sent_q,4 if args.witnessed_release and task_started is not None else 2,current_code))
                if a_enabled:
                    import native_a_damping_proof as a
                    frame(tx,1,a_profile['wire'] if a_last is not None and now-a_last<.03 else a.ZERO)
                if enabled and now>=output_due:
                    output_due=now+.008;current_task=task['id']if task else 0
                    if current_task!=output_task:output_epoch+=1;output_task=current_task
                    output_id+=1;requested=time.monotonic_ns();raw=struct.unpack('<I',struct.pack('<f',qpos[3]))[0]
                    sent=frame(tx,2047,bytes([3,0,51,81,0,0,0,0]))
                    received=frame(rx,0,bytes([3,0,51,81])+struct.pack('<I',raw))
                    sample=MotorOutputPositionObservation(state=1,valid=True,source_id=source,
                        register_address=81,sensor='output_encoder',motor_id=3,task_id=current_task,
                        observation_id=output_id,observation_epoch=output_epoch,bus_epoch=393,
                        profile='j4310_v12',direction=1.,software_offset=0.,mapping_p=12.5,mapping_v=50.,mapping_t=10.,
                        raw_value=raw,output_position=struct.unpack('<f',struct.pack('<I',raw))[0],
                        requested_steady=requested,tx_steady=sent,rx_steady=received,completed_steady=time.monotonic_ns(),
                        completed_count=output_id)
                    sample.header.stamp=node.get_clock().now().to_msg();output81.publish(sample)
                if args.witnessed_release and args.case!='release_no_motion':
                    qpos[1]=initial_positions[1]-(qpos[3]-initial_positions[3])
                for axis in(1,2,3):
                    active=(axis==3 and enabled)or(axis==1 and a_enabled)
                    unexpected=(axis==3 and args.case=='maintenance_enable'and mode==4 and mode_started is not None
                                and now-mode_started>.02 and not maintenance_cancelled)
                    active=active or unexpected
                    velocity=.207570 if active and args.case=='overspeed'and now-enabled_at>.02 else(commanded_v if active else 0.)
                    if axis==1:velocity=-commanded_v if args.witnessed_release and args.case!='release_no_motion'else 0.
                    if axis==3 and args.case=='release_overspeed'and stream_first is not None and now-stream_first>.05 and active:velocity=.207570
                    if axis==3 and args.case=='release_recoil'and off_at is not None and .004<now-off_at<.012:
                        velocity=-.23199 if args.velocity_comparison else -.10989
                    if args.case=='release_velocity_pulse'and axis in(1,3)and stream_first is not None and .01<now-stream_first<.03:
                        velocity=-.15873 if axis==1 else .13431
                    native=((qpos[axis]+12.5)%25)-12.5;pc=round((native+12.5)*65535/25)
                    vc=round((velocity+50)*4095/100);tc=2048
                    silence=(axis==3 and mode_started is not None and not unexpected and
                             (now-mode_started<.03 or(args.case=='maintenance_missing'and mode==4 and not maintenance_cancelled)))
                    if silence:ns=last_c_ns
                    else:
                        ns=frame(rx,0,bytes([axis|(int(active)<<4),pc>>8,pc&255,vc>>4,((vc&15)<<4)|(tc>>8),tc&255,25,25]))
                        if axis==3:last_c_ns=ns
                    if args.witnessed_release and axis in(1,3)and not silence:
                        decoded=-12.5+pc*25/65535;absolute=decoded+fixed_offsets[axis]
                        nf=MotorFeedback(motor_id=axis,feedback_count=count,receive_time=ns*1e-9,
                            native_position=decoded,absolute_position=absolute,position=absolute,absolute_position_valid=True,position_wraps=0,
                            velocity=-50+vc*100/4095,torque=-10+tc*20/4095,mos_temperature=25,rotor_temperature=25,
                            target_active=bool(active),target_position=commanded_q if axis==3 else 0.,applied_target_sequence=stream_sequence if axis==3 else a_seq)
                        if not(args.case=='release_feedback_missing'and axis==1 and task_started is not None and now-task_started>.10):native_feedback[axis].publish(nf)
                    m=MotorState(motor_id=axis,phase=2 if active else 0,status=int(active),mode=mode if axis==3 else 1,
                        ready=True,simulated=True,feedback_fresh=True,feedback_receive_time=ns*1e-9,feedback_count=count,
                        absolute_position=qpos[axis],absolute_position_valid=True,velocity=velocity,torque=0.,direction=1.,software_offset=0.,
                        active_source=(a_source if axis==1 else source)if active else'',lease_remaining=.9 if axis==3 and lease else 0.,
                        output_inhibited=axis==3 and inhibited,
                        error=('Setpoint validity expired'if release and stream_first is not None else'command publisher timeout')if axis==3 and inhibited else'',
                        task_active=axis==3 and task is not None)
                    if args.stop_state_lag and axis==3 and off_at is not None and 0<=now-off_at<.04:
                        m.phase=3
                    m.header.stamp=node.get_clock().now().to_msg();state[axis].publish(m)
                if count%5==0:
                    quiet=not enabled and not a_enabled and(off_at is None or now-off_at>=.03)
                    m=Status(epoch=393,backend='sim',ready=True,endpoint_ready=True,clients=3,
                        client_names=['a','b','c'],client_tokens=['1','2','3'],client_quiet=[not a_enabled,True,not enabled],
                        client_faults=[False]*3,client_rx_ready=[True]*3,heartbeat_sequences=[count]*3,all_quiet=quiet)
                    m.header.stamp=node.get_clock().now().to_msg();status.publish(m)
                    old=BilateralState(phase=0,controller_source='bilateral_b38c17e24969a0fc',command_count=10637,stop_confirmed=not enabled)
                    old.header.stamp=node.get_clock().now().to_msg();legacy.publish(old)
            mp=out/'parent/monitor.spawned.json'
            if mp.exists()and monitor_identity is None:
                # The exclusive receipt can exist before its writer finishes.
                # An incomplete observation is not process failure or permission
                # to terminate a still-running parent/guard.
                try:monitor_identity=json.loads(mp.read_text())
                except (json.JSONDecodeError,FileNotFoundError):pass
            monitor_result=out/'parent/monitor/RESULT.json'
            if child.poll()is not None and monitor_result.exists():
                pid=monitor_identity['pid'];proc=Path('/proc',str(pid))
                if not proc.exists():break
                try:dead=proc.joinpath('stat').read_text().rsplit(')',1)[1].split()[0]=='Z'
                except FileNotFoundError:dead=True
                if dead:break
            if child.poll()is not None and monitor_identity is None:break
            if args.a_fault=='monitor_loss' and child.poll()is not None and monitor_identity is not None and not Path('/proc',str(monitor_identity['pid'])).exists():break
            time.sleep(.0001)
        require(child.poll()is not None,'Private parent still live at deadline')
        require(not enabled and not a_enabled and not bad,'Private fixture not safely closed')
    except BaseException as e:
        failure=repr(e);write(out/'fixture-error.json',dict(error=failure,traceback=traceback.format_exc()))
    finally:
        if child.poll()is None:
            child.terminate()
            try:child.wait(timeout=2)
            except subprocess.TimeoutExpired:child.kill();child.wait(timeout=2)
        child.wait();log.close();err.close();node.destroy_node();rclpy.shutdown()
    monitor_result=out/'parent/monitor/RESULT.json';mr=json.loads(monitor_result.read_text())if monitor_result.exists()else None
    parent_result=out/'parent/RESULT.json';pr=json.loads(parent_result.read_text())if parent_result.exists()else None
    if args.a_fault=='monitor_loss':
        passed=(failure is None and kill_sent and child.returncode==1 and pr is not None and pr['restored_mode1']
            and 'Independent monitor exited before disabled closure' in str(pr['root_failure'])
            and any(v['name']=='parent_off_tail_after_monitor_loss' and v['duration']>=5. for v in pr['events'])
            and not enabled and not a_enabled and not bad and mr is None)
    else:passed=failure is None and mr is not None and mr['done'] and not enabled and not a_enabled and not bad
    if not passed:pass
    elif args.a_fault=='monitor_loss':pass
    elif args.a_fault=='unobserved':
        passed=(passed and child.returncode==1 and pr['restored_mode1'] and mr['stopped']
            and bool(a_records) and pr['proof']['fc_ns'] is None and mr['proof']['fc_ns'] is None
            and mr['proof']['a_damping']['source_count']==0 and 'observed live source' in str(mr['proof']['failure']))
    elif args.a_fault:
        passed=passed and child.returncode==1 and pr is not None and pr['restored_mode1'] and mr['stopped']
        passed=passed and len(a_records)==8 and 'A source missing20ms' in str((pr['proof']['failure'],mr['proof']['failure']))
    elif args.case=='nominal':passed=passed and child.returncode==0 and pr['passed']and pr['restored_mode1']and mr['proof']['failure']is None
    elif args.case in('source_probe','source_retry','source_late'):
        passed=passed and child.returncode==0 and pr['passed']and not pr['enabled_attempted']and not pr['mode_attempted']and len(pr['source_seen'])==len(mr['source_seen'])==3 and all(v['kind']==4 for v in records)
        if args.case in('source_retry','source_late'):
            passed=passed and pr['source_retired']==mr['source_retired']and len(mr['source_retired'])>=(2 if args.case=='source_retry'else 1)
        if args.case=='source_late':
            observed=[json.loads(s)for s in gzip.open(out/'parent/monitor/records.jsonl.gz','rt')]
            passed=passed and any(v['kind']=='retired_canary_arrived'for v in observed)
    elif args.case=='source_unobserved':passed=passed and child.returncode==1 and not pr['enabled_attempted']and not pr['mode_attempted']and not any(v['kind']in(1,7)or(v['kind']==2 and v['operation']in(1,4))for v in records)and not mr['source_seen']
    elif args.case=='mode_probe':passed=passed and child.returncode==0 and pr['passed']and pr['restored_mode1']and not pr['enabled_attempted']and len(mr['proof']['maintenance_history'])==2 and all(v['kind']not in(1,7)and not(v['kind']==2 and v['operation']==1)for v in records)
    elif args.case.startswith('maintenance_'):
        reasons=str((mr['proof']['failure'],pr['proof']['failure'])).lower()
        expected={'maintenance_stuck':'maintenance deadline','maintenance_missing':'feedback','maintenance_enable':''}[args.case]
        reason_matched=expected in reasons
        if args.case=='maintenance_missing'and 'state rx older than maintenance50ms/normal20ms'in reasons:
            observed=[json.loads(s)for s in gzip.open(out/'parent/monitor/records.jsonl.gz','rt')]
            stale=[v for v in observed if v['kind']=='state3'and v['value']['mode']==4
                and v['value']['phase']==v['value']['status']==0
                and v['at']-v['value']['feedback_receive_time']>=.05]
            # State and raw-feedback callbacks race to detect the same injected
            # loss. Accept this wording only with an actual stale C witness and
            # independent STOP within20ms of that witness.
            reason_matched=bool(stale)and bool(mr['controls'])and any(
                0<=mr['controls'][0]['at']-v['at']<=.02 for v in stale)
        passed=passed and child.returncode==1 and pr['restored_mode1']and not pr['enabled_attempted']and mr['stopped']and reason_matched and not any(v['kind']==7 or(v['kind']==2 and v['operation']==1)for v in records)
        if args.case=='maintenance_enable':
            observed=[json.loads(s)for s in gzip.open(out/'parent/monitor/records.jsonl.gz','rt')]
            injected=[v for v in observed if v['kind']=='RX'and v['value']['data'][0]==0x13]
            # A positive enabled status also removes the maintenance gap grace.
            # Accept either rejection path only with the actual injected witness
            # and a timely independent STOP; do not match just an error string.
            passed=passed and bool(injected)and bool(mr['controls'])and 0<=mr['controls'][0]['at']-injected[0]['value']['ns']*1e-9<=.05
    elif args.case=='overspeed':passed=passed and child.returncode==1 and pr is not None and pr['restored_mode1']and any('Measured velocity'in str(v)for v in(mr['proof']['failure'],pr['proof']['failure']))
    elif args.case=='tracking_miss':passed=passed and child.returncode==1 and pr['protocol_completed']and pr['tracking_passed']is False and pr['restored_mode1']and mr['proof']['failure']is None
    elif args.speed_gain_fault:
        passed=passed and child.returncode==1 and pr is not None and pr['restored_mode1']and not pr['enabled_attempted']
        passed=passed and mr['stopped']and not any(v['kind']==7 or(v['kind']==2 and v['operation']==1)for v in records)
        passed=passed and 'Speed gain'in str((pr['root_failure'],mr['proof']['failure']))
    elif args.integral_fault:
        passed=passed and child.returncode==1 and pr is not None and pr['restored_mode1']and not pr['enabled_attempted']
        passed=passed and mr['stopped']and not any(v['kind']==7 or(v['kind']==2 and v['operation']==1)for v in records)
        passed=passed and 'Integral' in str(pr['root_failure'])
    elif args.case in('release_nominal','release_source_loss','release_state_first','release_velocity_pulse','release_startup_raw_delay'):
        passed=passed and child.returncode==0 and pr['passed']and pr['release_passed']and pr['restored_mode1']and mr['proof']['failure']is None
        r=mr['proof']['release'];passed=passed and r is not None and r['handover']is not None
        if args.witnessed_release:
            low=pr['proof']['first_low_motion'];other=mr['proof']['first_low_motion']
            passed=passed and low is not None and low['passed'] and low==other
        passed=passed and r['last_sequence']==((3 if args.witnessed_release else 11)if args.case=='release_source_loss'else(6 if args.witnessed_release else(45 if args.endpoint_dwell else 35)))
    elif args.case in('release_no_motion','release_feedback_missing'):
        reason='No A/C motion witness'if args.case=='release_no_motion'else'Native A/C motion feedback missing/stale20ms'
        passed=passed and child.returncode==1 and pr is not None and pr['restored_mode1']and mr['stopped']and not stream_records
        passed=passed and reason in str((pr['proof']['failure'],mr['proof']['failure']))
    elif args.case.startswith('release_')and args.case!='release_parent_loss':
        passed=passed and child.returncode==1 and pr is not None and pr['restored_mode1']and mr['stopped']and bool(stream_records)
        reasons=str((pr['proof']['failure']if pr else None,mr['proof']['failure']if mr else None))
        if args.case in('release_overspeed','release_recoil'):passed=passed and 'Measured velocity'in reasons
        elif args.case=='release_state_missing':passed=passed and 'raw confirmation10ms'in reasons
        else:passed=passed and('release'in reasons.lower()or 'Independent monitor requested STOP'in reasons)
        if release_fault in('stale','duplicate','zero','rebound','endpoint','foreign','held'):
            fault_index=13 if args.endpoint_dwell else 3
            bad_target=stream_records[fault_index]if len(stream_records)>fault_index else None
            witness=bad_target is not None and {
                'stale':bad_target['age']>.03,
                'duplicate':bad_target['sequence']==stream_records[fault_index-1]['sequence'],
                'zero':bad_target['current_ratio']==0.,
                'rebound':bad_target['current_ratio']>stream_records[fault_index-1]['current_ratio'],
                'endpoint':bad_target['position']!=stream_records[0]['position'],
                'foreign':bad_target['client']!=config['source'],
                'held':bad_target['held'],
            }[release_fault]
            passed=passed and witness
    else:passed=passed and child.returncode==-9 and kill_sent and mr['stopped']and 'Parent pipe EOF'in mr['proof']['failure']
    controls=[v for v in records if v['client']==config['source']+'_stop']
    passed=passed and all(v['kind']==2 and v['operation']==2 for v in controls)
    if args.case=='release_velocity_pulse':
        passed=passed and all(.1<mr['proof']['maxima'][str(a)]['velocity']<=.2 for a in(1,3))
    if args.case=='release_startup_raw_delay':
        passed=passed and startup_suppressed>0 and pr['proof']['motion_bootstrap_deferred']>0
    lag_evidence=None
    if args.stop_state_lag:
        observed=[json.loads(s)for s in gzip.open(out/'parent/records.jsonl.gz','rt')]
        lagged=[v['value']for v in observed if v['kind']=='state3'and v['value']['phase']==3 and v['value']['status']==0]
        restored=[v for v in records if v['axis']==3 and v['kind']==2 and v['operation']==4 and v['mode']==1]
        lag_evidence=dict(observed_stopping_states=len(lagged),off_at=off_at,mode1_requests=restored)
        passed=passed and bool(lagged)and len(restored)==1 and restored[0]['at']-off_at>=.09
    result=dict(passed=bool(passed),case=args.case,error=failure,parent_returncode=child.returncode,
        parent_process_absent=not Path('/proc',str(child.pid)).exists(),monitor_identity=monitor_identity,
        monitor_process_absent=monitor_identity is not None and not Path('/proc',str(monitor_identity['pid'])).exists(),
        monitor_stop_calls=controls,records=records,unexpected=bad,runner_sha256=config['runner_sha256'],
        stream_records=stream_records,release=release,fixture_sha256=sha(__file__),stop_state_lag=lag_evidence,
        a_stream_records=a_records,joint_damping=args.joint_damping,a_disabled=not a_enabled,
        startup_raw_release=startup_raw_release,startup_suppressed=startup_suppressed,
        proof_sha256=sha(Path(__file__).with_name('native_mode4_move_proof.py')),private=True,hardware_admission=False)
    write(out/'RESULT.json',result);print(json.dumps({k:result[k]for k in('passed','case','error','parent_returncode','monitor_process_absent')}),flush=True)
    return 0 if passed else 1


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--environment',type=Path,required=True);ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--slow-move',action='store_true')
    ap.add_argument('--integral-zero',action='store_true')
    ap.add_argument('--speed-proportional',action='store_true')
    ap.add_argument('--speed-gain-fault',choices=('wrong','missing'))
    ap.add_argument('--endpoint-dwell',action='store_true')
    ap.add_argument('--stop-state-lag',action='store_true')
    ap.add_argument('--velocity-comparison',action='store_true')
    ap.add_argument('--joint-damping',action='store_true')
    ap.add_argument('--a-native-damping',type=int,choices=(1,3),default=1)
    ap.add_argument('--moving-release',action='store_true')
    ap.add_argument('--witnessed-release',action='store_true')
    ap.add_argument('--a-fault',choices=('source_loss','monitor_loss','unobserved'))
    ap.add_argument('--integral-fault',choices=('wrong','missing'))
    ap.add_argument('--case',choices=('nominal','overspeed','parent_loss','tracking_miss','source_probe','source_unobserved','source_retry','source_late',
        'mode_probe','maintenance_stuck','maintenance_missing','maintenance_enable','release_nominal','release_source_loss','release_unobserved',
        'release_stale','release_duplicate','release_zero','release_rebound','release_endpoint','release_foreign','release_held',
        'release_parent_loss','release_overspeed','release_recoil','release_state_first','release_state_missing','release_velocity_pulse',
        'release_wire_freeze','release_no_motion','release_feedback_missing','release_startup_raw_delay'),required=True)
    raise SystemExit(run(ap.parse_args()))
