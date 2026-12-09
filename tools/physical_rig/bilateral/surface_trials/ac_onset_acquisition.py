"""Private read-only DDS worker; bounded nonblocking forwarding to the source."""
from pathlib import Path
import base64
import gc
import hashlib
import json
import os
import socket
import struct
import sys
import time
from ac_onset_contract import validate_run_mode
from onset_acquisition import Pending, catalog, encode, acknowledge_close
from onset_coordination import write, directory
from onset_guard_heartbeat import Heartbeat
from onset_reply_filter import reply_client


def main():
    role, path, digest = sys.argv[1:]
    assert role == 'acquisition'
    payload = Path(path).read_bytes(); assert hashlib.sha256(payload).hexdigest() == digest
    c = json.loads(payload); validate_run_mode(c)
    assert c['virtual'] and c['source_acquisition_process'] is True
    assert os.environ['ROS_DOMAIN_ID'] == '209' and not os.environ.get('LD_PRELOAD')
    assert not os.environ.get('RMW_FASTRTPS_PUBLICATION_MODE')
    for ref in c['software'].values():
        assert hashlib.sha256(Path(ref['path']).read_bytes()).hexdigest() == ref['sha256']
    signals = directory(c); out = Path(c['output'])
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from can_bus.msg import Frame, Status
    from dm_motor_interfaces.msg import MotorState, MotorReply, MotorOutputPositionObservation
    types = {v.__name__: v for v in (Frame, Status, MotorState, MotorReply, MotorOutputPositionObservation)}
    rclpy.init(); node = rclpy.create_node('private_onset_acquisition', enable_rosout=False,
                                         start_parameter_services=False)
    specifications = catalog(c['prefix']); subscriptions = []
    for typ, topic, depth, reliability, durability in specifications:
        qos = QoSProfile(depth=depth,
            reliability=ReliabilityPolicy.RELIABLE if reliability == 'reliable' else ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL if durability == 'transient' else DurabilityPolicy.VOLATILE)
        subscriptions.append(node.create_subscription(types[typ], topic, lambda _: None, qos, raw=True))
    # Only this owned ordinary worker and its middleware threads are pinned.
    scheduling = {}
    for task in Path('/proc/self/task').iterdir():
        tid = int(task.name); assert os.sched_getscheduler(tid) == os.SCHED_OTHER
        cpu = 11 if tid == os.getpid() else 13
        assert cpu in os.sched_getaffinity(tid); os.sched_setaffinity(tid, {cpu})
        scheduling[tid] = dict(policy=os.sched_getscheduler(tid), affinity=sorted(os.sched_getaffinity(tid)))
    start = Path('/proc/self/stat').read_text().split()[21]
    binary = c['software']['heartbeat_binary']
    heartbeat = Heartbeat(binary['path'], binary['sha256'], signals/'ACQUISITION-HEARTBEAT.bin',
                          os.getpid(), start, writer=True)
    server = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    server.bind(str(signals/'ACQUISITION.sock')); os.chmod(signals/'ACQUISITION.sock', 0o600)
    server.listen(1); server.settimeout(10.)
    heartbeat.beat(time.monotonic_ns())
    write(signals/'ACQUISITION-READY.json', dict(pid=os.getpid(), start_ticks=start, config_sha256=digest,
          catalog=specifications, scheduling=scheduling, source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()))
    connection = None; queue = Pending(); records = []; sequence = 0
    passed = False; problem = None; peer = None; stop = None
    try:
        connection, _ = server.accept(); connection.setblocking(False)
        pid, uid, gid = struct.unpack('3i', connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
        expected = ['/usr/bin/python3', '-B', c['software']['ac_onset_runtime.py']['path'], 'source', path, digest]
        assert uid == os.getuid() and Path('/proc', str(pid), 'cmdline').read_bytes().split(b'\0')[:-1] == [os.fsencode(v) for v in expected]
        peer = dict(pid=pid, uid=uid, gid=gid, start_ticks=Path('/proc', str(pid), 'stat').read_text().split()[21])
        gc.collect(); gc.disable(); deadline = time.monotonic()+40.
        while True:
            begun = time.monotonic_ns()
            assert time.monotonic() < deadline, 'Acquisition finite lifecycle deadline'
            try:
                control = connection.recv(32)
            except BlockingIOError:
                control = None
            if control is not None:
                assert control == b'CLOSE', 'Acquisition source disconnected without close'
                closed = json.loads((out/'source-CONTROL-CLOSED.json').read_text())
                assert closed['config_sha256'] == digest and closed['pid'] == peer['pid']
                stop = dict(at=time.monotonic_ns(), source_closed=closed)
                stop['ack_sent'] = acknowledge_close(connection)
                passed = True; break
            for index, sub in enumerate(subscriptions):
                with sub.handle:
                    got = sub.handle.take_message(sub.msg_type, True)
                received = time.monotonic_ns()
                if got is None:
                    continue
                data = got[0]
                if specifications[index][0] == 'MotorReply' and reply_client(data) != 'session287-ac-onset-source':
                    continue
                sequence += 1
                packet = encode(sequence, received, index, data)
                record = dict(sequence=sequence, index=index, received=received, sent=None,
                              payload=base64.b64encode(data).decode('ascii'), sha256=hashlib.sha256(data).hexdigest())
                queue.append(packet, record); records.append(record)
            queue.flush(connection)
            heartbeat.beat(begun)
            time.sleep(.0001)
    except BaseException as error:
        problem = repr(error)
        write(signals/'ACQUISITION-FAILED.json', dict(at=time.monotonic_ns(), pid=os.getpid(), problem=problem))
    finally:
        heartbeat_summary = heartbeat.summary(); heartbeat.close()
        if connection is not None: connection.close()
        server.close(); (signals/'ACQUISITION.sock').unlink(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        gc.enable()
        write(out/'acquisition-RECORDS.json', dict(records=records, peer=peer, catalog=specifications,
              queue=dict(peak_bytes=queue.peak_bytes, peak_packets=queue.peak_packets,
                         pending_bytes=queue.bytes, pending_packets=len(queue.items)), stop=stop))
        write(out/'acquisition-RESULT.json', dict(passed=passed, problem=problem, sequence=sequence,
              pid=os.getpid(), start_ticks=start, config_sha256=digest, scheduling=scheduling,
              heartbeat=heartbeat_summary, motor_publishers=0, hardware_admission=False))
    if not passed: raise RuntimeError(problem)


if __name__ == '__main__':
    main()
