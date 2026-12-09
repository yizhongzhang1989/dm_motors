"""Actual source executable on isolated domain209 synthetic ROS inputs only.

No motor driver, broker or bilateral controller is started. Constant position
deliberately forces reference limiting; this is not a physical tracking test.
"""
import argparse
import csv
import gc
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import traceback
import uuid


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary',type=Path,required=True)
    parser.add_argument('--plan',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case',choices=('normal','stale','infeasible'),required=True)
    args=parser.parse_args()
    assert os.environ['ROS_DOMAIN_ID']=='209' and os.environ['ROS_LOCALHOST_ONLY']=='1'
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from can_bus.msg import Frame,Status
    from dm_motor_interfaces.msg import MotorState,MotorSetpoint,MotorRequest
    from signed_loading_audit import verify_guards
    args.output.mkdir()
    os.sched_setaffinity(0,{12})
    prefix='/dwell_relative_private418_1612_'+str(os.getpid())+'_1'
    client='bounded_fixture_'+uuid.uuid4().hex;token='private_fixture_token';epoch=161201
    pose=float(next(csv.DictReader(args.plan.open()))['position'])
    pc=int((pose+12.5)*65535/25)
    rclpy.init()
    node=rclpy.create_node('bounded_source_fixture',enable_rosout=False,start_parameter_services=False)
    qos=QoSProfile(depth=8,reliability=ReliabilityPolicy.BEST_EFFORT)
    reliable=QoSProfile(depth=128,reliability=ReliabilityPolicy.RELIABLE)
    raw_pub=node.create_publisher(Frame,prefix+'/can/clients/'+token+'/rx',qos)
    state_pub=node.create_publisher(MotorState,prefix+'/motor_3/state',qos)
    bus_pub=node.create_publisher(Status,prefix+'/can/status',qos)
    targets=[];controls=[]
    def target(message):
        targets.append(dict(sequence=message.sequence,source=message.client_id,
                            position=message.target.position,kp=message.target.kp,kd=message.target.kd,
                            velocity=message.target.velocity,torque=message.target.torque))
    def control(message):
        controls.append(dict(source=message.client_id,operation=message.operation,at=time.monotonic()))
    subscriptions=[node.create_subscription(MotorSetpoint,prefix+'/motor_3/target',target if i==0 else lambda m:None,reliable) for i in range(4)]
    subscriptions.append(node.create_subscription(MotorRequest,prefix+'/motor_3/control',control,reliable))
    state=MotorState();state.motor_id=3;state.master_id=0;state.mode=1;state.direction=1.
    state.pmax=12.5;state.vmax=50.;state.tmax=10.;state.ready=True;state.simulated=True
    state.absolute_position_valid=True;state.mos_temperature=25;state.rotor_temperature=25
    bus=Status();bus.ready=True;bus.endpoint_ready=True;bus.epoch=epoch;bus.backend='virtual';bus.port=''
    bus.client_names=[prefix+'/motor_3/motor_controller'];bus.client_tokens=[token]
    command=[str(args.binary),'--plan',str(args.plan),'--client',client,'--commands',str(args.output/'commands.jsonl'),
             '--summary',str(args.output/'summary.json'),'--required-target-readers','4',
             '--private-fixed-c-endpoint','1','--guard-epoch',str(epoch),'--guard-token',token,
             '--topic-prefix',prefix,'--bounded-unloaded-reference','1']
    process=subprocess.Popen(['/usr/bin/taskset','--cpu-list','14',*command],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                             stderr=(args.output/'stderr.log').open('xb'),bufsize=0,start_new_session=True)
    os.set_blocking(process.stdout.fileno(),False)
    identity=dict(pid=process.pid,start_ticks=Path('/proc',str(process.pid),'stat').read_text().rsplit(') ',1)[1].split()[19],
                  command=command,prefix=prefix,binary_sha256=hashlib.sha256(args.binary.read_bytes()).hexdigest(),physical=False)
    (args.output/'SPAWN.json').write_text(json.dumps(identity,indent=2)+'\n')
    events=[];sent=[];raw=[];pending=b'';phase='ready';arm_due=None;go_ns=0
    last_raw=last_state=0.;boot=time.monotonic();failure=None;injected_at=None
    def send(line):
        process.stdin.write((line+'\n').encode());process.stdin.flush();sent.append(dict(at=time.monotonic(),line=line))
    was_gc=gc.isenabled();gc.disable()
    try:
        while process.poll() is None:
            now=time.monotonic();assert now-boot<40,'Finite source fixture timeout'
            elapsed=(time.monotonic_ns()-go_ns)*1e-9 if go_ns else 0.
            if now-last_state>=.002:
                state.status=0 if phase in ('ready','probe','check') else 1
                state.header.stamp=node.get_clock().now().to_msg();state_pub.publish(state)
                bus.header.stamp=state.header.stamp;bus_pub.publish(bus);last_state=now
            inject=bool(go_ns and elapsed>=2 and args.case!='normal')
            if inject and injected_at is None:injected_at=now
            if now-last_raw>=.0005 and not (inject and args.case=='stale'):
                ns=time.monotonic_ns();vc=2029 if inject and args.case=='infeasible' else 2047;tc=2047
                frame=Frame();frame.can_id=0;frame.length=8
                frame.data=[(state.status<<4)|3,pc>>8,pc&255,vc>>4,((vc&15)<<4)|(tc>>8),tc&255,25,25]
                frame.received_steady=ns;frame.header.stamp=node.get_clock().now().to_msg();raw_pub.publish(frame)
                raw.append(dict(ns=ns,position_code=pc,velocity_code=vc,status=state.status));last_raw=now
            rclpy.spin_once(node,timeout_sec=0.)
            try:chunk=os.read(process.stdout.fileno(),65536)
            except BlockingIOError:chunk=b''
            pending+=chunk
            while b'\n' in pending:
                line,pending=pending.split(b'\n',1);event=json.loads(line);events.append(event)
                if event['type']=='READY':phase='probe';send('PROBE')
                elif event['type']=='PROBED':phase='check';send('CHECK')
                elif event['type']=='CHECKED':phase='arming';arm_due=time.monotonic()+.012
                elif event['type']=='ARMED':
                    go_ns=time.monotonic_ns()+60000000;send('GO_AT '+str(go_ns));phase='scheduled'
            if arm_due and time.monotonic()>=arm_due:send('ARM');arm_due=None
            time.sleep(.00005)
    except BaseException:failure=traceback.format_exc()
    finally:
        if process.poll() is None:
            try:send('ABORT')
            except (OSError,BrokenPipeError):pass
            until=time.monotonic()+1
            while process.poll() is None and time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.001)
        if process.poll() is None:process.send_signal(signal.SIGTERM)
        try:process.wait(timeout=2)
        except subprocess.TimeoutExpired:process.kill();process.wait()
        until=time.monotonic()+.05
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.001)
        node.destroy_node();rclpy.shutdown()
        if was_gc:gc.enable()
    summary=json.loads((args.output/'summary.json').read_text())
    rows=[json.loads(line) for line in (args.output/'commands.jsonl').read_text().splitlines()]
    live=[row for row in rows if row['phase']!='neutral']
    received={row['sequence']:row for row in targets if row['source']==client}
    raw_by_ns={row['ns']:row for row in raw}
    checks=dict(no_harness_error=failure is None,source_exited=process.poll() is not None,
                neutral_observed=any(row['source']==client and row['operation']==MotorRequest.NEUTRAL for row in controls),
                governor_selected=summary.get('bounded_unloaded_reference') is True,
                limiter_exercised=any(row['reference_limited'] for row in live),
                all_commands_raw_bound=all(row['guard_frame_ns'] in raw_by_ns for row in live),
                all_commands_ROS_received=all(row['sequence'] in received and all(received[row['sequence']][key]==row[key]
                    for key in ('position','velocity','kp','kd','torque')) for row in live),
                all_reference_bounds=all(row['reference_guard_bound']<=.65 and row['reference_guard_age']<.006 for row in live),
                probe_arm_unchanged=all(not row['reference_limited'] for row in live if row['phase']!='plan'))
    if args.case=='normal':
        checks.update(normal_completion=summary.get('success') is True and process.returncode==0,
                      full_endpoint=26<=summary.get('actual_duration',0)<26.004)
    else:
        checks.update(injection_observed=injected_at is not None,failure_completion=summary.get('success') is False and process.returncode!=0,
                      expected_reason=summary.get('reason')==('static guard range/freshness boundary' if args.case=='stale'
                          else 'No admissible bounded reference; source must withdraw'))
    guard=verify_guards(rows)
    report=dict(passed=all(checks.values()),checks=checks,case=args.case,failure=failure,source=summary,
                source_returncode=process.returncode,events=events,sent=sent,injected_at=injected_at,
                targets=len(targets),guard_audit=guard,physical_motion_invocations=0,controller_starts=0,
                scope='Source and ROS transport integration only; no plant, physical matching or complete runtime admission.')
    for name,value in [('RESULT.json',report),('RAW-SENT.json',raw),('TARGETS-RECEIVED.json',targets)]:
        (args.output/name).write_text(json.dumps(value,indent=2)+'\n')
    print(json.dumps(dict(passed=report['passed'],case=args.case,checks=checks,reason=summary.get('reason'))),flush=True)
    return 0 if report['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
