"""Private DDS watchdog failure fixture; fake disabled motors, no real driver."""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
import time
from ac_independent_io import Child,require
from ac_independent_prepare import ref
from test_ac_independent_proof import config
from ac_independent_binding import contract_digest


def fake_driver(output):
    require(os.environ.get('ROS_DOMAIN_ID')=='213'and os.environ.get('ROS_LOCALHOST_ONLY')=='1',
            'Isolated fixture domain required')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from dm_motor_interfaces.msg import MotorState,MotorFeedback,MotorRequest,MotorReply,MotorSetpoint,BilateralState
    from can_bus.msg import Frame,Status
    rclpy.init();n=Node('ac_fake_disabled_drivers',start_parameter_services=False,enable_rosout=False)
    q=QoSProfile(depth=4096,reliability=ReliabilityPolicy.RELIABLE)
    tx=n.create_publisher(Frame,'/can/main/tx_observed',q);rx=n.create_publisher(Frame,'/can/main/rx',q)
    bus=n.create_publisher(Status,'/can/main/status',q);legacy=n.create_publisher(BilateralState,'/bilateral_control/state',q)
    pubs={a:(n.create_publisher(MotorState,f'/motor_{a}/state',q),n.create_publisher(MotorFeedback,f'/motor_{a}/feedback',q),
             n.create_publisher(MotorReply,f'/motor_{a}/control_result',q))for a in (1,2,3)}
    controls=[];bad=[];subscriptions=[]
    def control(a,msg):
        now=time.monotonic_ns();controls.append(dict(axis=a,kind=msg.kind,operation=msg.operation,source=msg.client_id,time=now))
        if msg.kind!=2 or msg.operation!=2 or msg.client_id!='monitor_stop':
            bad.append('Unexpected control');return
        frame=Frame(can_id=a,received_steady=now,length=8,data=[255]*7+[253]);frame.header.stamp=n.get_clock().now().to_msg();tx.publish(frame)
        result=MotorReply(client_id=msg.client_id,request_id=msg.request_id,kind=2,success=True)
        result.header.stamp=n.get_clock().now().to_msg();pubs[a][2].publish(result)
    for a in (1,2,3):
        subscriptions.append(n.create_subscription(MotorRequest,f'/motor_{a}/control',lambda m,a=a:control(a,m),q))
        subscriptions.append(n.create_subscription(MotorSetpoint,f'/motor_{a}/target',lambda m:bad.append('Unexpected target'),q))
    os.set_blocking(0,False);print(json.dumps(dict(type='READY')),flush=True)
    boot=time.monotonic();due=boot;count=0
    try:
        while time.monotonic()-boot<20.:
            rclpy.spin_once(n,timeout_sec=0.)
            try:
                if os.read(0,128):break
            except BlockingIOError:pass
            now=time.monotonic()
            if now<due:
                time.sleep(min(.0001,due-now));continue
            due+=.002;count+=1
            for a in (1,2,3):
                ns=time.monotonic_ns();stamp=ns*1e-9;pc=32767;vc=2047;tc=2047
                pos=-12.5+pc*25/65535;vel=-50+vc*100/4095;tor=-10+tc*20/4095
                frame=Frame(can_id=0,received_steady=ns,length=8,data=[a,pc>>8,pc&255,vc>>4,((vc&15)<<4)|(tc>>8),tc&255,23,22])
                frame.header.stamp=n.get_clock().now().to_msg();rx.publish(frame)
                feedback=MotorFeedback(motor_id=a,feedback_count=count,receive_time=stamp,position=pos,native_position=pos,
                    absolute_position=pos,absolute_position_valid=True,velocity=vel,torque=tor,mos_temperature=23,rotor_temperature=22)
                pubs[a][1].publish(feedback)
                state=MotorState(motor_id=a,master_id=0,phase=0,status=0,ready=True,mode=1,simulated=False,
                    feedback_fresh=True,feedback_receive_time=stamp,feedback_count=count,direction=1.,software_offset=0.,
                    pmax=12.5,vmax=50.,tmax=10.,absolute_position_valid=True,position=pos,native_position=pos,
                    absolute_position=pos,velocity=vel,torque=tor,mos_temperature=23,rotor_temperature=22)
                state.header.stamp=n.get_clock().now().to_msg();pubs[a][0].publish(state)
            if count%10==0:
                b=Status(epoch=1,ready=True,endpoint_ready=True,clients=3,client_names=['a','b','c'],
                         client_tokens=['1','2','3'],client_faults=[False]*3,client_quiet=[True]*3,client_rx_ready=[True]*3)
                b.header.stamp=n.get_clock().now().to_msg();bus.publish(b)
                old=BilateralState(phase=0,stop_confirmed=True,controller_source='bilateral_b38c17e24969a0fc',command_count=10637)
                old.header.stamp=n.get_clock().now().to_msg();legacy.publish(old)
    finally:
        n.destroy_node();rclpy.shutdown()
        Path(output).write_text(json.dumps(dict(controls=controls,bad=bad,samples=count),indent=2)+'\n')
        print(json.dumps(dict(type='DONE',controls=len(controls),bad=bad)),flush=True)


def coordinate(args):
    require(os.environ.get('ROS_DOMAIN_ID')=='213'and os.environ.get('ROS_LOCALHOST_ONLY')=='1'and 'LD_PRELOAD'not in os.environ,
            'Private domain213/no preload required')
    out=args.output;out.mkdir();c=config()
    for item in c['bus_identity']['clients']:item['token']=str(item['token'])
    w=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact')
    c.update(private_domain=213,hardware_admission=False,software={},
        protocol='ac_independent_damping_v1',session='private_watchdog_'+args.case,
        raw_reader=ref('/home/robot/Documents/dm_motors/tools/physical_rig/bilateral/raw_observer/pipe_reader.py'),
        raw_rx=ref(w/'raw-observer-build/build/raw_rx_observer'),raw_tx=ref(w/'surface19-raw-tx-build/build/raw_tx_observer'))
    c['software']={p.name:ref(p)for p in args.source.glob('*.py')}
    c['contract']=contract_digest(c)
    config_path=out/'config.json';config_path.write_text(json.dumps(c,indent=2)+'\n')
    driver=monitor=None;error=None;records={};sent=[]
    try:
        driver=Child([sys.executable,str(Path(__file__).resolve()),'--fake-driver',str(out/'driver.json')],out,'driver')
        def pump():
            if driver:driver.drain()
            if monitor:monitor.drain()
        def wait(predicate,deadline):
            while not predicate():
                require(time.monotonic()<deadline,'Private fixture deadline');pump();time.sleep(.0002)
            pump()
        wait(lambda:driver.milestone('READY')is not None,time.monotonic()+3.)
        monitor=Child([sys.executable,str(args.source/'ac_independent_monitor.py'),'--config',str(config_path),
                       '--output',str(out/'monitor-result.json'),'--private'],out,'monitor')
        deadline=time.monotonic()+8.
        while monitor.milestone('READY')is None:
            pump();require(monitor.process.poll()is None and time.monotonic()<deadline,'Monitor readiness failed')
            time.sleep(.0002)
        if args.case == 'eof':
            monitor.process.stdin.close()
        elif args.case == 'signal':
            monitor.process.send_signal(signal.SIGTERM)
        # Intentionally stop heartbeat while keeping the parent pipe open.
        # No ARM, producer, ENABLE, target, CAN hardware or real driver exists.
        wait(lambda:monitor.process.poll()is not None,time.monotonic()+8.)
    except BaseException as e:error=repr(e)
    finally:
        if monitor:
            if monitor.process.poll()is None:
                try:monitor.process.stdin.close()
                except Exception:pass
            records['monitor']=monitor.reap(lambda:None,timeout=5.)
        if driver:
            try:driver.send('STOP\n')
            except Exception:pass
            records['driver']=driver.reap(lambda:None,timeout=2.)
    result=dict(case=args.case,error=error,records=records,hardware_admission=False,source=ref(Path(__file__)),private_domain=213)
    try:
        require(error is None,error)
        require(records['monitor']['returncode']==1 and records['driver']['returncode']==0,'Unexpected child exits')
        m=json.loads((out/'monitor-result.json').read_text());d=json.loads((out/'driver.json').read_text())
        expected={'heartbeat':'heartbeat200ms','eof':'Parent pipe EOF','signal':'Monitor signal 15'}[args.case]
        require(expected in m['proof']['failure'],'Expected watchdog failure absent')
        require(m['proof']['finished']is not None and m['proof']['off']['duration']>=2.,'Independent full off tail missing')
        require(not m['cleanup_errors']and not m['closure']['errors'],'Watchdog cleanup errors')
        require(not d['bad']and {r['axis']for r in d['controls']}=={1,2,3}
                and all(r['kind']==2 and r['operation']==2 and r['source']=='monitor_stop'for r in d['controls']),
                'Watchdog emitted unexpected controls')
        require(all(v['returncode']==0 for v in m['closure']['raw'].values()),'Raw helper not closed normally')
        result['passed']=True;result['monitor_result']=ref(out/'monitor-result.json');result['driver_result']=ref(out/'driver.json')
    except BaseException as e:result['passed']=False;result['audit_error']=repr(e)
    (out/'RESULT.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(passed=result['passed'],error=error,audit_error=result.get('audit_error'))),flush=True)
    return 0 if result['passed']else 1


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--fake-driver');ap.add_argument('--source',type=Path);ap.add_argument('--output',type=Path)
    ap.add_argument('--case',choices=['heartbeat','eof','signal'],default='heartbeat')
    a=ap.parse_args()
    if a.fake_driver:fake_driver(a.fake_driver)
    else:raise SystemExit(coordinate(a))
