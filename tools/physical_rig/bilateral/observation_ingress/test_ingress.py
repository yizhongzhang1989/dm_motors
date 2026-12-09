"""Focused offline framing plus isolated real ROS transport tests; no hardware.
Run under the frozen output81 interface environment with ROS_DOMAIN_ID=209.
"""
import hashlib
import json
import os
import struct
import sys
import time
import unittest
from pathlib import Path
from pipe_reader import CAPACITY, HEADER, MAGIC, Decoder, OutputObservationPipe


class FramingTests(unittest.TestCase):
    def record(self, **kw):
        fields=dict(magic=MAGIC,size=4,axis=1,version=1,seq=1,stamp=100)
        fields.update(kw)
        return HEADER.pack(*fields.values())+b'abcd'

    def test_fragmentation_and_multiple_records(self):
        d=Decoder();r=self.record()
        for b in r[:-1]:
            d.feed(bytes([b]));self.assertIsNone(d.pop(200))
        d.feed(r[-1:]+self.record(seq=2,axis=3,stamp=101))
        self.assertEqual(d.pop(200)[:2],(1,b'abcd'))
        self.assertEqual(d.pop(200)[:2],(3,b'abcd'))
        self.assertIsNone(d.pop(200))

    def test_bad_envelopes_fail(self):
        for kw in [dict(magic=0),dict(size=0),dict(size=CAPACITY),dict(axis=2),
                   dict(version=2),dict(seq=2),dict(stamp=0),dict(stamp=201)]:
            with self.subTest(kw=kw):
                d=Decoder();d.feed(self.record(**kw))
                with self.assertRaises(RuntimeError):d.pop(200)

    def test_backward_clock_duplicate_and_overflow_fail(self):
        for kw in [dict(seq=1),dict(seq=2,stamp=99)]:
            d=Decoder();d.feed(self.record());d.pop(200);d.feed(self.record(**kw))
            with self.assertRaises(RuntimeError):d.pop(200)
        with self.assertRaises(RuntimeError):Decoder().feed(b'x'*(2*CAPACITY+1))


def transport(binary):
    assert os.environ['ROS_DOMAIN_ID']=='209' and os.environ['ROS_LOCALHOST_ONLY']=='1'
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from dm_motor_interfaces.msg import MotorOutputPositionObservation as M
    rclpy.init();node=Node('output81_fixture_'+str(os.getpid()),start_parameter_services=False)
    qos=QoSProfile(depth=16,reliability=ReliabilityPolicy.BEST_EFFORT)
    pubs={a:node.create_publisher(M,f'/motor_{a}/output_position_observation',qos)for a in(1,3)}
    expected={};seen={};delays=[];children=[]
    digest=hashlib.sha256(Path(binary).read_bytes()).hexdigest()
    def receive(axis,m):
        key=(axis,m.observation_id)
        assert key not in seen and m==expected[key],key
        seen[key]=m;delays.append((time.monotonic_ns()-m.rx_steady)*1e-6)
    def start(callback):
        p=OutputObservationPipe(binary,digest,callback);children.append(p)
        until=time.monotonic()+6
        while time.monotonic()<until:
            assert p.p.poll()is None
            rclpy.spin_once(node,timeout_sec=.002)
            if all(pub.get_subscription_count()==1 for pub in pubs.values()):return p
        raise AssertionError('isolated subscriber discovery timeout')
    def msg(axis,i):
        m=M();m.motor_id=axis;m.state=1;m.valid=True;m.session_locked=True
        m.source_id='software_fixture';m.register_address=81;m.sensor='output_encoder'
        m.bus_epoch=123;m.observation_epoch=456;m.observation_id=i;m.completed_count=i
        m.task_id=789;m.profile='software_only';m.direction=1.;m.mapping_p=12.5
        m.raw_value=1065353216;m.output_position=1.;m.rx_steady=time.monotonic_ns()
        m.tx_steady=m.rx_steady-100000;m.requested_steady=m.tx_steady-100000
        m.completed_steady=m.rx_steady+1000
        return m
    report={}
    try:
        p=start(receive)
        # Discovery count alone does not acknowledge that data is deliverable.
        # Probe delivery is outside the separately counted 600-record protocol.
        ready_until=time.monotonic()+3;probe=10000
        while set(a for a,_ in seen)!={1,3}:
            assert time.monotonic()<ready_until,('probe timeout',len(seen))
            probe+=1
            for a in(1,3):
                m=msg(a,probe);expected[(a,probe)]=m;pubs[a].publish(m)
            deadline=time.monotonic()+.05
            while time.monotonic()<deadline:
                p.spin_once();time.sleep(.0005)
        probe_rows=len(seen);base_sequence=p.decoder.sequence
        expected.clear();seen.clear();delays.clear()
        started=time.monotonic();next_publish=started;i=0
        while i<300 or len(seen)<600:
            now=time.monotonic();assert now-started<8,dict(sent=len(expected),received=len(seen),missing=sorted(set(expected)-set(seen))[:40])
            if i<300 and now>=next_publish:
                i+=1;next_publish=now+.01
                for a in(1,3):
                    m=msg(a,i);expected[(a,i)]=m;pubs[a].publish(m)
                # Same consumer does bounded foreground work between drains.
                stop=time.monotonic()+.001
                while time.monotonic()<stop:pass
            for _ in range(8):
                p.spin_once()
                if not p.poll_may_have_work:break
            time.sleep(.0005)
        assert len(seen)==600 and p.decoder.sequence-base_sequence==600
        stamp=p.last_metadata;assert stamp['callback_ns']<=stamp['parent_ns']
        last_rx=max(m.rx_steady for m in seen.values());time.sleep(.025)
        p.spin_once();assert (time.monotonic_ns()-last_rx)>20_000_000
        assert max(m.rx_steady for m in seen.values())==last_rx
        report['normal']=dict(sent=600,received=600,readiness_probe_rows=probe_rows,all_fields_exact=True,
          parser_timestamp_preserved=True,missing_new_data_remains_stale_after_20ms=True,
          max_parent_age_ms=max(delays),p99_parent_age_ms=sorted(delays)[int(.99*len(delays))])
        report['normal_child']=p.close();children.remove(p)
        # A stopped consumer must cause fatal bounded IPC overflow, not silent loss.
        p=start(lambda *_:None);started=time.monotonic();j=0
        while p.p.poll()is None and time.monotonic()-started<4:
            j+=1
            for a in(1,3):pubs[a].publish(msg(a,j))
            time.sleep(.001)
        assert p.p.poll()==5,'overflow must terminate reader'
        try:p.spin_once()
        except RuntimeError:report['overflow_raised_to_caller']=True
        else:raise AssertionError('dead helper accepted')
        report['overflow_child']=p.close();children.remove(p)
        p=start(lambda *_:None)
        bad=msg(3,1);pubs[1].publish(bad);until=time.monotonic()+2
        while p.p.poll()is None and time.monotonic()<until:time.sleep(.002)
        assert p.p.poll()==5,'cross-topic axis mismatch must terminate'
        report['wrong_axis_child']=p.close();children.remove(p)
        report.update(passed=True,hardware_commands=0,domain=209,localhost_only=True,
          guard_or_control_changes=False,full_parent_stop_integration_tested=False,
          limits='Synthetic transport fixture does not reproduce all AB560 DDS load or prove the physical fault repaired.')
        return report
    finally:
        for p in children:p.close()
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    suite=unittest.defaultTestLoader.loadTestsFromTestCase(FramingTests)
    result=unittest.TextTestRunner().run(suite)
    if not result.wasSuccessful():sys.exit(1)
    report=transport(sys.argv[1]);report['framing_tests']=result.testsRun
    Path(sys.argv[2]).open('x').write(json.dumps(report,indent=2));print(json.dumps(report))
