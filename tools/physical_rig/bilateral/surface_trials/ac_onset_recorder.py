"""Independent completion/plant recorder. No motor publisher or control API."""
from pathlib import Path
import gc
import base64
from onset_reply_filter import reply_client
from ac_onset_contract import validate_run_mode
import hashlib
import json
import os
import sys
import time


from onset_coordination import write, directory, WRITE_TIMINGS


def main():
    role, path, digest = sys.argv[1:]
    assert role == 'recorder'
    payload = Path(path).read_bytes()
    assert hashlib.sha256(payload).hexdigest() == digest
    c = json.loads(payload)
    out = Path(c['output']);signals=directory(c)
    validate_run_mode(c, recorder=True)
    basis=c.get('recording_basis','plant');assert basis in ('plant','feedback')
    assert c['virtual'] or basis=='feedback'
    assert os.environ['ROS_DOMAIN_ID'] == str(c['domain']) and not os.environ.get('LD_PRELOAD')
    assert not os.environ.get('RMW_FASTRTPS_PUBLICATION_MODE')
    for ref in c['software'].values():
        assert hashlib.sha256(Path(ref['path']).read_bytes()).hexdigest() == ref['sha256']
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.convert import message_to_ordereddict as asdict
    from can_bus.msg import TxCompletion, Frame
    from dm_motor_interfaces.msg import SimulationState, MotorReply, MotorState
    from rclpy.serialization import deserialize_message
    rclpy.init()
    node = rclpy.create_node('session288_ac_onset_recorder', enable_rosout=False,
                            start_parameter_services=False)
    completed, physical, subscriptions = [], [], []
    raw_replies = []
    latest_physical = {}
    received, states = [], []
    latest_raw, latest_state, latest_state_feedback = {}, {}, {}
    ready = moving = passed = False
    problem = None
    last_dispatch = last_completion = 0
    cutoff = drain_start = None
    epoch = None
    discovery_gaps = []

    def completion(message):
        nonlocal last_dispatch, last_completion, epoch
        now = time.monotonic_ns()
        completed.append(dict(at=now, value=message))
        assert message.dispatch_id > last_dispatch
        assert message.frame.received_steady > last_completion
        if last_dispatch and message.dispatch_id != last_dispatch + 1:
            discovery_gaps.append(dict(previous=last_dispatch, current=message.dispatch_id, at=now))
            assert not ready, 'completion gap after recorder readiness'
        if epoch is None:
            epoch = message.epoch
        assert message.epoch == epoch
        if not c['virtual']:assert epoch==c['epoch']
        last_dispatch, last_completion = message.dispatch_id, message.frame.received_steady

    def plant(message):
        nonlocal moving
        now = time.monotonic_ns()
        physical.append(dict(at=now, value=message))
        assert message.motor_id in (1, 2, 3) and message.virtual_bus_confirmed
        assert not message.error and not message.feedback_paused
        latest_physical[message.motor_id] = message.simulation_time * 1e9
        if c['fault'] == 'moving' and not moving and message.motor_id == c.get('onset_witness',{}).get('axis',3) and message.enabled and abs(message.velocity) >= .025:
            moving = True
            write(signals/'MOVING.json', dict(at=now, velocity=message.velocity,
                                          position=message.position,
                                          simulation_time=message.simulation_time))

    def sub(kind, topic, callback, reliability, raw=False):
        qos = QoSProfile(depth=8192, reliability=reliability)
        subscriptions.append((node.create_subscription(kind, topic, callback, qos, raw=raw), callback))

    def feedback(message):
        now=time.monotonic_ns()
        received.append(dict(at=now,value=message))
        d=message.data
        if message.can_id!=0 or message.length!=8 or len(d)!=8:return
        if d[0] in (1,2,3) and d[1]==0 and d[2] in (51,85,170):return
        if d[0] not in (1,2,3,17,18,19):return
        axis=d[0]&15
        assert message.received_steady>latest_raw.get(axis,0),'independent raw chronology'
        latest_raw[axis]=message.received_steady

    def state(axis,message):
        now=time.monotonic_ns();states.append(dict(axis=axis,at=now,value=message))
        assert message.motor_id==axis and message.simulated==c['virtual']
        latest_state[axis]=now
        latest_state_feedback[axis]=message.feedback_receive_time*1e9

    def coverage_times():
        return latest_physical if basis=='plant' else latest_raw

    sub(TxCompletion, c['prefix']+'/can/main/tx_completed', completion, ReliabilityPolicy.RELIABLE)
    if basis=='feedback':sub(Frame,c['prefix']+'/can/main/rx',feedback,ReliabilityPolicy.BEST_EFFORT)
    for axis in (1, 2, 3):
        if c['virtual']:
            sub(SimulationState, c['prefix']+'/device_'+str(axis)+'/simulation/state', plant,
                ReliabilityPolicy.BEST_EFFORT)
        if basis=='feedback':sub(MotorState,c['prefix']+'/motor_'+str(axis)+'/state',
                                lambda message,axis=axis:state(axis,message),ReliabilityPolicy.BEST_EFFORT)
        sub(MotorReply, c['prefix']+'/motor_'+str(axis)+'/control_result',
            lambda data, axis=axis: raw_replies.append(dict(axis=axis, at=time.monotonic_ns(), data=data)),
            ReliabilityPolicy.RELIABLE, raw=True)

    def pump():
        for _ in range(32):
            progressed = False
            for subscription, callback in subscriptions:
                with subscription.handle:
                    message = subscription.handle.take_message(subscription.msg_type, subscription.raw)
                if message is not None:
                    callback(message[0])
                    progressed = True
            if not progressed:
                break

    started = time.monotonic()
    try:
        gc.collect()
        gc.disable()
        while True:
            pump()
            now = time.monotonic_ns()
            assert time.monotonic()-started < 45., 'finite recorder deadline'
            times=coverage_times()
            state_ready=basis=='plant' or set(latest_state)=={1,2,3} and all(0<=now-t<20000000 for t in latest_state.values())
            if not ready and len(completed) >= 20 and set(times) == {1, 2, 3} and state_ready:
                assert all(0 <= now-t < 20000000 for t in times.values())
                ready = True
                write(signals/'RECORDER-READY.json', dict(pid=os.getpid(),
                      start_ticks=Path('/proc/self/stat').read_text().split()[21],
                      at=now, config_sha256=digest, epoch=epoch))
            closed = [out/(role+'-CONTROL-CLOSED.json') for role in ('guardian', 'source')]
            requested_stop = signals/'RECORDER-STOP.json'
            if cutoff is None and (all(p.exists() for p in closed) or requested_stop.exists()):
                values = [json.loads(p.read_text())['at'] for p in closed if p.exists()]
                if requested_stop.exists():
                    values.append(json.loads(requested_stop.read_text())['at'])
                cutoff, drain_start = max(values), time.monotonic()
            if cutoff is not None:
                covered=last_completion>=cutoff and set(times)=={1,2,3} and all(t>=cutoff for t in times.values())
                if basis=='feedback':covered=covered and set(latest_state_feedback)=={1,2,3} and all(t>=cutoff for t in latest_state_feedback.values())
                if c['virtual']:covered=covered and set(latest_physical)=={1,2,3} and all(t>=cutoff for t in latest_physical.values())
                if covered:
                    passed = True
                    break
                assert time.monotonic()-drain_start < 1., 'recorder cutoff coverage'
            time.sleep(.0002)
    except BaseException as error:
        problem = repr(error)
        write(signals/'RECORDER-FAILED.json', dict(at=time.monotonic_ns(), pid=os.getpid(), problem=problem))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        write(out/'recorder-CAPTURE-CLOSED.json', dict(at=time.monotonic_ns(),
              passed=passed, problem=problem, cutoff=cutoff,
              completion_count=len(completed), physical_count=len(physical), reply_count=len(raw_replies)))
        gc.enable()
        for lane in (completed, physical, received, states):
            for row in lane:
                row['value'] = asdict(row['value'])
        control_replies = []
        for row in raw_replies:
            data = row.pop('data')
            owner = reply_client(data)
            if owner in ('session287-ac-onset-source', 'session287-ac-onset-guardian'):
                control_replies.append(dict(axis=row['axis'], at=row['at'], value=asdict(deserialize_message(data, MotorReply))))
            row['cdr_base64'] = base64.b64encode(data).decode('ascii')
        write(out/'recorder-RECORDS.json', dict(completed=completed, physical=physical,
              raw_replies=raw_replies, control_replies=control_replies,
              discovery_gaps=discovery_gaps, cutoff=cutoff, last_completion=last_completion,
              last_physical=latest_physical,received=received,states=states,
              last_raw=latest_raw,last_state=latest_state,last_state_feedback=latest_state_feedback,
              recording_basis=basis,coordination_writes=WRITE_TIMINGS))
        write(out/'recorder-RESULT.json', dict(passed=passed, problem=problem,
              config_sha256=digest, source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              cutoff=cutoff, has_control_publishers=False, real_hardware=not c['virtual'],recording_basis=basis,coordination_writes=WRITE_TIMINGS))
    if not passed:
        raise RuntimeError(problem)
    print(json.dumps(dict(role='recorder', passed=True,
                         completed=len(completed), physical=len(physical))), flush=True)


if __name__ == '__main__':
    main()
