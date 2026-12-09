"""Private ROS-domain source boundary test; synthetic contexts, no device model.

The fixture creates no real driver, CAN socket or enable request. It supplies
typed sent-command snapshots with a 6ms delivery delay and observes the actual
C++ source's four target subscriptions and source-scoped NEUTRAL.
"""
from pathlib import Path
import os,sys,json,time,subprocess,select,collections,uuid,math,gc
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict as convert_ros_message_to_dictionary
from dm_motor_interfaces.msg import MotorSetpoint,MotorRequest
from can_bus.msg import TxCompletion

def require(ok,message):
    if not ok:raise AssertionError(message)
def write(path,value):
    with Path(path).open('x')as f:json.dump(value,f,indent=2);f.write('\n')
def encode(p,v,kp,kd,ff):
    def q(x,lo,hi,b):
        require(math.isfinite(x)and lo<=x<=hi,'fixture native range')
        return int((x-lo)/(hi-lo)*((1<<b)-1))
    p,v,kp,kd,ff=q(p,-12.5,12.5,16),q(v,-50,50,12),q(kp,0,500,12),q(kd,0,5,12),q(ff,-10,10,12)
    return [p>>8,p&255,v>>4,((v<<4)|(kp>>8))&255,kp&255,kd>>4,((kd<<4)|(ff>>8))&255,ff&255]
def compact(v,published):
    c=v.context
    return dict(dispatch=v.dispatch_id,published=published,completed=v.send_completed_steady,
        source=c.source_id,token=v.token,epoch=v.epoch,publisher=c.publisher_id,lifecycle=c.lifecycle,
        source_sequence=c.source_sequence,source_stamp_ns=c.source_stamp_ns,accepted=c.accepted_steady,
        valid_until=c.valid_until_steady,prepared=c.prepared_steady,feedback_received=c.feedback_received_steady,
        feedback_count=c.feedback_count,native_position=c.feedback_position,absolute_position=c.feedback_absolute_position,
        velocity=c.feedback_velocity,frame=list(v.frame.data),axis=c.motor_id)

def run(binary,plan,directory,case):
    require(os.environ.get('ROS_DOMAIN_ID')=='209','private domain209 required')
    require(case in ('full','gap','epoch','source','token','lifecycle','stale_a','future_c','eof','abort'),'unknown fault')
    D=Path(directory);require(D.is_dir(),'output directory missing')
    source='identify_private_'+uuid.uuid4().hex;asource='bilateral_private_'+uuid.uuid4().hex
    rclpy.init();node=Node('finite_loading_private_fixture',start_parameter_services=False)
    qos=QoSProfile(depth=8192,reliability=ReliabilityPolicy.RELIABLE)
    publisher=node.create_publisher(TxCompletion,'/can/main/tx_completed',qos)
    received=[];neutral=[];latest=None;accepted=0;counts=[0]*4
    def target(message,index):
        nonlocal latest,accepted
        require(message.client_id==source,'foreign target source')
        counts[index]+=1
        if index==0:
            latest=message;accepted=time.monotonic_ns()
            received.append(dict(at=accepted,value=convert_ros_message_to_dictionary(message)))
    subscriptions=[node.create_subscription(MotorSetpoint,'/motor_3/target',lambda m,i=i:target(m,i),QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE))for i in range(4)]
    def control(message):
        require(message.client_id==source and message.kind==MotorRequest.OPERATION and message.operation==MotorRequest.NEUTRAL,'unexpected motor operation')
        neutral.append(dict(at=time.monotonic_ns(),value=convert_ros_message_to_dictionary(message)))
    subscriptions.append(node.create_subscription(MotorRequest,'/motor_3/control',control,QoSProfile(depth=64,reliability=ReliabilityPolicy.RELIABLE)))
    argv=[binary,'--plan',plan,'--client',source,'--commands',str(D/'commands.jsonl'),'--summary',str(D/'summary.json'),
        '--loading-epoch','42','--loading-a-source',asource,'--loading-a-token','token_A','--loading-c-token','token_C',
        '--loading-trace',str(D/'loading.jsonl'),'--ready-timeout','8','--arm-timeout','5','--go-timeout','5']
    write(D/'INTENT.json',dict(argv=argv,case=case,domain=209,synthetic_contexts=True,no_hardware=True,delivery_delay=.006))
    boot=time.monotonic();process=subprocess.Popen(argv,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,bufsize=0)
    write(D/'PRODUCER.spawned.json',dict(pid=process.pid,started=time.monotonic(),argv=argv,proc_stat=Path(f'/proc/{process.pid}/stat').read_text()))
    os.set_blocking(process.stdout.fileno(),False);os.set_blocking(process.stderr.fileno(),False)
    output=b'';errors=b'';buffer=b'';events=[];queue=collections.deque();witness=[]
    stage='ready';transition=0.;armed=False;started=0.;dispatch=0;tick=0;next_tick=time.monotonic_ns();injected=0;frozen=None
    exception=None;emergency=False
    # This finite synthetic publisher allocates retained witness dictionaries.
    # Defer cyclic collection until acquisition ends; do not relax source age
    # limits to accommodate fixture pauses. Refcount destruction stays active.
    gc_was_enabled=gc.isenabled();gc.disable()
    def send(command):process.stdin.write((command+'\n').encode());process.stdin.flush()
    try:
        while process.poll()is None:
            now=time.monotonic();require(now-boot<38,'private finite test timeout')
            for _ in range(12):rclpy.spin_once(node,timeout_sec=0.)
            for stream in select.select([process.stdout,process.stderr],[],[],0)[0]:
                data=os.read(stream.fileno(),65536)
                if stream is process.stderr:errors+=data;continue
                output+=data;buffer+=data
                while b'\n'in buffer:
                    line,buffer=buffer.split(b'\n',1)
                    if not line:continue
                    event=json.loads(line);events.append(event)
                    if event['type']=='READY':require(stage=='ready','duplicate READY');send('PROBE');stage='probe'
                    elif event['type']=='PROBED':require(stage=='probe','PROBED phase');transition=now+.10;stage='check_wait'
                    elif event['type']=='CHECKED':require(stage=='check','CHECKED phase');transition=now+.10;stage='arm_wait'
                    elif event['type']=='ARMED':require(stage=='arm','ARMED phase');transition=now+.10;stage='go_wait'
                    elif event['type']=='START':require(stage=='go','START phase');started=event['started'];stage='running'
            if stage=='check_wait'and now>=transition:send('CHECK');stage='check'
            if stage=='arm_wait'and now>=transition:send('ARM');armed=True;stage='arm'
            if stage=='go_wait'and now>=transition:send('GO');stage='go'
            if started and now-started>=1. and case!='full'and not injected:
                injected=time.monotonic_ns()
                if case=='eof':process.stdin.close()
                elif case=='abort':send('ABORT')
            fault=bool(injected)
            now_ns=time.monotonic_ns()
            if now_ns>=next_tick:
                tick+=1;next_tick=now_ns+1000000
                for axis in (1,2,3):
                    dispatch+=1
                    if fault and case=='gap'and axis==1 and not any(x.get('gap_injected')for x in events):
                        dispatch+=1;events.append(dict(gap_injected=True,at=now_ns))
                    v=TxCompletion();v.epoch=43 if fault and case=='epoch'else 42;v.dispatch_id=dispatch
                    v.token={1:'token_A',2:'token_B',3:'token_C'}[axis];v.client_name=f'/motor_{axis}/motor_controller'
                    v.origin=0;v.active=False;v.request_sequence=dispatch
                    v.submitted_steady=now_ns+100;v.selected_steady=now_ns+200;v.send_started_steady=now_ns+300;v.send_completed_steady=now_ns+400
                    v.frame.can_id=0x7ff;v.frame.length=8;v.frame.data=[axis,0,0xcc,0,0,0,0,0]
                    active=armed and axis in (1,3)and latest is not None and latest.sequence>=3 and not neutral
                    if active:
                        c=v.context;c.present=True;c.motor_id=axis;c.absolute_position_valid=True;c.lifecycle=7
                        c.source_id=asource if axis==1 else source;c.publisher_id='synthetic_A'if axis==1 else 'synthetic_C'
                        c.mapping_p=12.5;c.mapping_v=50.;c.mapping_t=10.
                        c.feedback_count=tick;c.feedback_received_steady=now_ns-1000000;c.prepared_steady=now_ns
                        c.feedback_position=(4.5-(latest.target.position-9.476997024490728))if axis==1 else latest.target.position-.001
                        c.feedback_absolute_position=c.feedback_position;c.feedback_velocity=0.
                        if axis==1:
                            c.source_sequence=tick;c.source_stamp_ns=time.time_ns();c.accepted_steady=now_ns-100000;c.valid_until_steady=now_ns+30000000
                            c.position=c.feedback_position;c.velocity=0.;c.kp=0.;c.kd=.8;c.feedforward=-.1
                            if fault and case=='stale_a':
                                if frozen is None:frozen=(c.feedback_count,c.feedback_received_steady,c.feedback_position)
                                c.feedback_count,c.feedback_received_steady,c.feedback_position=frozen;c.feedback_absolute_position=c.feedback_position
                        else:
                            c.source_sequence=latest.sequence;c.source_stamp_ns=latest.header.stamp.sec*10**9+latest.header.stamp.nanosec
                            c.accepted_steady=accepted;c.valid_until_steady=accepted+50000000
                            c.position=latest.target.position;c.velocity=latest.target.velocity;c.kp=latest.target.kp;c.kd=latest.target.kd;c.feedforward=latest.target.torque
                            if fault and case=='source':c.source_id='foreign'
                            if fault and case=='token':v.token='foreign'
                            if fault and case=='lifecycle':c.lifecycle=8
                            if fault and case=='future_c':c.source_sequence+=100
                        v.active=True;v.frame.can_id=axis;v.frame.data=encode(c.position,c.velocity,c.kp,c.kd,c.feedforward)
                    queue.append((now_ns+6000000,v))
            while queue and queue[0][0]<=time.monotonic_ns():
                _,v=queue.popleft();publisher.publish(v)
                if v.context.present:witness.append(compact(v,time.monotonic_ns()))
            time.sleep(.0001)
        for _ in range(30):rclpy.spin_once(node,timeout_sec=.001)
    except BaseException as error:
        exception=repr(error)
    finally:
        if process.poll()is None:
            emergency=True
            try:send('ABORT')
            except (OSError,ValueError):pass
            deadline=time.monotonic()+1.
            while process.poll()is None and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.001)
            if process.poll()is None:process.terminate()
            try:process.wait(timeout=2)
            except subprocess.TimeoutExpired:process.kill();process.wait(timeout=2)
        for stream in (process.stdout,process.stderr):
            os.set_blocking(stream.fileno(),True);data=stream.read()
            if stream is process.stdout:output+=data
            else:errors+=data
        node.destroy_node();rclpy.shutdown()
        if gc_was_enabled:gc.enable()
        write(D/'PRODUCER.json',dict(command=argv,started=boot,finished=time.monotonic(),child_pid=process.pid,child_exit_confirmed=process.poll()is not None,
            returncode=process.returncode,stdout=output.decode(),stderr=errors.decode(),exception=exception,emergency_cleanup=emergency))
        for name,rows in [('received.jsonl',received),('neutral.jsonl',neutral),('witness.jsonl',witness)]:
            with(D/name).open('x')as f:
                for row in rows:f.write(json.dumps(row,separators=(',',':'))+'\n')
        write(D/'FIXTURE.json',dict(events=events,counts=counts,injected=injected,started=started,exception=exception,emergency_cleanup=emergency))
    require(exception is None and not emergency,'fixture failed: '+str(exception))
    summary=json.loads((D/'summary.json').read_text());commands=[json.loads(l)for l in(D/'commands.jsonl').open()]
    require(len(neutral)==1 and sum(c['phase']=='neutral'for c in commands)==1,'exactly one source neutral required')
    require(summary['axes']['3']['neutral_dds_acked'],'neutral DDS acknowledgement')
    require(all(n['value']['request_id']==1<<62 for n in neutral),'source neutral request identity')
    plan_commands=[c for c in commands if c['phase']=='plan'];require(plan_commands,'no actual source plan messages')
    require(all(c['monotonic_before']<summary['started']+26 for c in plan_commands),'target past finite endpoint')
    require(len({r['value']['sequence']for r in received})==len(received),'duplicate published source sequence')
    require(all(c['kp']==20.085470085470085 and c['kd']==.3998778998778999 and c['velocity']==0. for c in plan_commands),'original native P/D/V requests changed')
    require(max(abs(c['torque'])for c in plan_commands)<=.4,'adaptive amplitude bound')
    require(summary['loading_rows']==len(plan_commands),'trace covers every adaptive publish')
    expected={'full':'fixed_plan_end','gap':'loading_input_dispatch_gap','epoch':'loading_input_global_identity_or_clock',
        'source':'loading_input_source_changed','token':'loading_input_axis_identity_or_sample','lifecycle':'loading_input_axis_order_or_owner',
        'stale_a':'loading_input_stale_pair','future_c':'loading_input_axis_identity_or_sample','eof':'stdin_eof','abort':'stdin_abort'}[case]
    require(summary['reason']==expected,f"wrong termination: {summary['reason']} expected {expected}")
    require(summary['success']==(case=='full')and process.returncode==(0 if case=='full'else 1),'termination result mismatch')
    if injected:require(0<neutral[0]['at']-injected<100000000,'fault withdrawal exceeded100ms')
    result=dict(passed=True,case=case,reason=summary['reason'],plan_commands=len(plan_commands),max_source_gap=summary['max_gap'],
        maximum_receive_work_ns=summary['maximum_receive_work_ns'],neutral_delay_ms=(neutral[0]['at']-injected)*1e-6 if injected else None,
        synthetic_contexts=True,fixture_cyclic_collection_deferred=True,hardware_admission=False)
    write(D/'RESULT.json',result);print(json.dumps(result),flush=True)

if __name__=='__main__':run(*sys.argv[1:])
