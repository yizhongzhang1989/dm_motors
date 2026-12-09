"""Finite pure tests of independent A damping/off proof; no ROS or hardware."""
import copy
import json
import unittest
from ac_independent_proof import AProof, ACProof, A_TARGET, A_CODES, FD, FC, ZERO, REJECT_DISABLED
from c26_base import FIRST, FIRST_CODES


def clocked(row, now):
    return dict(row, source_stamp_ns=round(now*1e9), source_now_ns=round(now*1e9))


def target(seq, now, source='a'):
    ns = round(now*1e9)
    return dict(client_id=source, sequence=seq, request_id=seq, valid_for=.05, token='',
                hold_until_lease_expiry=False, target=dict(A_TARGET),
                header=dict(stamp=dict(sec=ns//10**9, nanosec=ns%10**9)), source_stamp_ns=ns, source_now_ns=ns)


def reply(seq, now, success, message='', source='a'):
    return dict(client_id=source, target_sequence=seq, request_id=seq, success=success, message=message,
                source_stamp_ns=round(now*1e9), kind=11)


def wire(raw, now, axis=1):
    # Acquisition precedes the synthetic callback. Avoid constructing a future
    # packet through a decimal-float -> integer-ns -> float round trip.
    return dict(can_id=axis, received_steady=round(now*1e9)-1, length=8,
                fd=False, error=False, extended=False, rtr=False, data=list(bytes.fromhex(raw)))


def encode(c):
    p,v,k,d,t=c
    return bytes([p>>8,p&255,v>>4,((v&15)<<4)|(k>>8),k&255,d>>4,((d&15)<<4)|(t>>8),t&255]).hex()


def state(active=False, now=1., source='a'):
    return dict(phase=2 if active else 0, status=int(active), target_active=active,
                active_source=source if active else '', control_owner='', task_active=False,
                output_inhibited=False, feedback_receive_time=now, applied_target_sequence=3 if active else 0,
                accepted_target_sequence=3 if active else 0, velocity=0., active_target=dict(A_TARGET))


def metadata(seq, stamp, source='a'):
    return dict(type='PROBED' if seq == 1 else 'CHECKED', client_id=source, valid_for=.05,
                axes={'1':dict(last_sequence=seq, request_id=seq, probe_count=seq,
                              stamp_sec=int(stamp), stamp_nanosec=round((stamp-int(stamp))*1e9))})


def ready():
    p=AProof('a',1.)
    p.state(state(),1.)
    for seq,t in [(1,1.01),(2,1.02)]:
        p.target(target(seq,t),t)
        p.reply(reply(seq,t+.001,False,REJECT_DISABLED),t+.001)
    p.phase('A_DISCOVERY',1.03,dict(probe=metadata(1,1.01),check=metadata(2,1.02)))
    p.phase('A_ENABLE',1.04)
    p.control(clocked(dict(client_id='a',kind=2,operation=1,request_id=100),1.04),1.04)
    p.control_reply(clocked(dict(client_id='a',kind=2,request_id=100,success=True),1.042),1.042)
    p.wire(wire(ZERO,1.041),1.041)
    p.wire(wire(FC,1.042),1.042)
    p.phase('A_ARM',1.044)
    p.target(target(3,1.045),1.045)
    p.reply(reply(3,1.046,True),1.046)
    p.wire(wire(encode(A_CODES),1.047),1.047)
    p.state(state(True,1.048),1.048)
    assert p.preparation(1.048)
    p.phase('A_START',1.05,dict(armed=1.045,started=1.051,observed=1.052))
    return p


class ATests(unittest.TestCase):
    def test_normal_preparation_and_direct_fd(self):
        p=ready();p.tick(2.)
        p.phase('A_FD',32.25)
        p.control(clocked(dict(client_id='a',kind=2,operation=2,request_id=101),32.25),32.25)
        p.wire(wire(FD,32.251),32.251)
        p.control_reply(clocked(dict(client_id='a',kind=2,request_id=101,success=True),32.252),32.252)
        self.assertTrue(p.operation_proved(2))
        p.phase('A_OFF',32.253,dict(producer_received=32.253));p.tick(32.3)
        self.assertAlmostEqual(p.fd_wire,32.251, places=8)

    def test_late_rejection_requires_target_and_actual_fd(self):
        p=ready();p.phase('A_FD',32.25)
        p.reply(reply(4,32.252,False,REJECT_DISABLED),32.252)
        p.target(target(4,32.2505),32.253)
        self.assertIsNone(p.late_rejections[0]['proved'])
        p.wire(wire(FD,32.251),32.254)
        self.assertIsNotNone(p.late_rejections[0]['proved'])

    def test_negative_paths(self):
        tests=[('early_rejection',lambda p:p.reply(reply(4,2.,False,REJECT_DISABLED),2.)),
               ('neutral_before_fd',lambda p:p.wire(wire(ZERO,2.),2.)),
               ('wrong_tuple',lambda p:p.wire(wire(encode((32767,2047,0,818,2050)),2.),2.)),
               ('unexpected_fd',lambda p:p.wire(wire(FD,2.),2.)),
               ('foreign_source',lambda p:p.target(target(4,2.,'foreign'),2.)),
               ('sequence_gap',lambda p:p.target(target(5,2.),2.)),
               ('partial_plan',lambda p:p.target(dict(target(4,2.),target=dict(A_TARGET,kp=1.)),2.)),
               ('NEUTRAL_operation',lambda p:p.control(dict(client_id='a',kind=2,operation=10,request_id=999),2.)),
               ('unproved_OFF',lambda p:p.phase('A_OFF',2.)),
               ('reenable',lambda p:p.wire(wire(FC,2.),2.)),
               ('stale_target',lambda p:p.target(dict(target(4,2.),source_now_ns=2020000000),2.02))]
        for name,run in tests:
            with self.subTest(name=name):
                with self.assertRaises(ValueError):run(ready())

    def test_late_rejection_timeout_and_bad_chronology(self):
        p=ready();p.phase('A_FD',32.25)
        p.reply(reply(4,32.252,False,REJECT_DISABLED),32.252)
        with self.assertRaisesRegex(ValueError,'evidence deadline'):p._resolve_late(32.273)
        p=ready();p.phase('A_FD',32.25);p.wire(wire(FD,32.251),32.251)
        p.target(target(4,32.252),32.252)
        with self.assertRaisesRegex(ValueError,'chronology'):
            p.reply(reply(4,32.250,False,REJECT_DISABLED),32.253)

    def test_no_mit_after_fd_and_no_new_publication_after_notice(self):
        p=ready();p.phase('A_FD',32.25);p.wire(wire(FD,32.251),32.251)
        with self.assertRaisesRegex(ValueError,'MIT after'):p.wire(wire(encode(A_CODES),32.252),32.252)
        p.phase('A_OFF',32.253,dict(producer_received=32.253))
        with self.assertRaisesRegex(ValueError,'publication after'):p.target(target(4,32.254),32.254)

    def test_nonrenewing_preparation_deadline(self):
        p=ready();p.prepared=None;p.start=None
        with self.assertRaisesRegex(ValueError,'preparation50ms'):p.tick(1.091)

    def test_driver_zero_before_first_arm_target_is_startup_only(self):
        p=ready();p.start=p.prepared=p.first_hold=None
        p.wire(wire(ZERO,1.049),1.050)
        p.wire(wire(encode(A_CODES),1.051),1.052)
        self.assertIsNotNone(p.first_hold)
        with self.assertRaisesRegex(ValueError,'premature NEUTRAL'):p.wire(wire(ZERO,1.053),1.054)
        p=ready();p.start=p.prepared=p.first_hold=None
        with self.assertRaisesRegex(ValueError,'premature NEUTRAL'):p.wire(wire(ZERO,1.091),1.092)


def config():
    identity={a:dict(motor_id=a,master_id=0,mode=1,simulated=False,direction=1.,software_offset=0.,pmax=12.5,vmax=50.,tmax=10.)for a in (1,2,3)}
    return dict(a_source='a',c_source='c',identities=identity,origins={str(a):0. for a in identity},
                native_entry={a:dict(position=0.,tolerance=25/65535)for a in (1,3)},
                bus_identity=dict(epoch=1,clients=[dict(name='a',token=1),dict(name='b',token=2),dict(name='c',token=3)],observer_dropped=0),
                legacy_witness=dict(controller_source='bilateral_b38c17e24969a0fc',angle_offset_target=0.,command_count=10637,disturbance_id=0,angle_offset_id=0),
                stop_sources=['parent_stop','monitor_stop'])


def feedback(a,t,count=1,active=False):
    return dict(motor_id=a,feedback_count=count,receive_time=t,position=0.,native_position=0.,absolute_position=0.,
                absolute_position_valid=True,velocity=0.,torque=0.,mos_temperature=23,rotor_temperature=22,
                target_active=active,applied_target_sequence=3 if active else 0)


class CompositeTests(unittest.TestCase):
    def test_fd_requires_independent_off_not_notice_or_tx(self):
        p=ACProof(config(),1.);p.armed=1.1;p.a=ready()
        p.samples={a:feedback(a,2.)for a in (1,2,3)}
        with self.assertRaisesRegex(ValueError,'independently proved'):p.phase('A_FD',6.,None,6.)
        p.off.axes[3]['fd']=1.5
        with self.assertRaisesRegex(ValueError,'independently proved'):p.phase('A_FD',6.,None,6.)
        p.off.axes[3]['matched']=dict(receive_time=2.)
        p.c26.fd_reply={'success':True}
        with self.assertRaisesRegex(ValueError,'plus5s'):p.phase('A_FD',6.999,None,6.999)
        with self.assertRaisesRegex(ValueError,'plus5s'):p.phase('A_FD',7.051,None,7.051)
        p.phase('A_FD',7.001,None,7.001)
        self.assertEqual(p.off.axes[1]['fence'],7.001)

    def test_off_notice_requires_actual_pair_and_operation_reply(self):
        p=ACProof(config(),1.);p.armed=1.1;p.a=ready();p.a.fd_fence=32.25;p.a.fd_wire=32.251
        p.samples={a:feedback(a,32.252)for a in (1,2,3)}
        with self.assertRaisesRegex(ValueError,'same-acquisition'):p.phase('A_OFF',32.253,dict(receive_time=32.252,producer_received=32.253),32.253)
        p.off.axes[1]['matched']=dict(receive_time=32.252)
        with self.assertRaisesRegex(ValueError,'same-acquisition'):p.phase('A_OFF',32.253,dict(receive_time=32.252,producer_received=32.253),32.253)
        p.a.control(clocked(dict(client_id='a',kind=2,operation=2,request_id=101),32.25),32.25)
        p.a.control_reply(clocked(dict(client_id='a',kind=2,request_id=101,success=True),32.252),32.252)
        p.phase('A_OFF',32.253,dict(receive_time=32.252,producer_received=32.253),32.253)
        self.assertEqual(p.off.fence,32.253)

    def test_B_no_mit_or_enable(self):
        for raw in [ZERO,FC,encode(A_CODES)]:
            with self.subTest(raw=raw):
                p=ACProof(config(),1.)
                p.dispatch('tx',wire(raw,2.,2),2.)
                self.assertIn('B MIT',p.failure)

    def test_complete_native_estimate_not_ff_only(self):
        p=ACProof(config(),1.);p.armed=1.1
        p.wire[1].append(dict(time=2.,decoded=(.1,0.,20.,1.,0.)))
        p.dispatch('feedback',1,feedback(1,2.001),2.001)
        self.assertIn('P+D+FF',p.failure)
        self.assertEqual(p.peaks[1]['native'],2.)

    def test_fd_tx_does_not_remove_native_guard(self):
        p=ACProof(config(),1.);p.armed=1.1
        p.wire[1].append(dict(time=2.,decoded=(.1,0.,20.,1.,0.)))
        p.off.begin_axis(1,2.,0);p.off.wire(wire(FD,2.001))
        p.dispatch('feedback',1,feedback(1,2.002),2.002)
        self.assertIn('P+D+FF',p.failure)

    def test_per_axis_stale_gap_and_speed(self):
        for change in ['stale','count','speed','travel','temperature']:
            with self.subTest(change=change):
                p=ACProof(config(),1.);p.armed=1.1;p.feedback(2,feedback(2,2.),2.)
                f=feedback(2,2.002,2)
                now=2.002
                if change=='stale':now=2.023
                if change=='count':f['feedback_count']=3
                if change=='speed':f['velocity']=.51
                if change=='travel':f['position']=.201
                if change=='temperature':f['mos_temperature']=50
                p.dispatch('feedback',2,f,now)
                self.assertIsNotNone(p.failure)

    def test_C_anchor_bound_from_plan(self):
        self.assertEqual(int((FIRST['position']+12.5)*65535/25),FIRST_CODES[0])

    def test_expired_startup_feedback_after_fresh_is_not_installed(self):
        p=ACProof(config(),1.)
        p.feedback(3,feedback(3,2.,1),2.)
        p.feedback(3,feedback(3,2.002,2),2.024)
        self.assertEqual(p.samples[3]['feedback_count'],1)
        self.assertEqual(p.startup_feedback_discarded[3]['count'],1)
        self.assertFalse(p.fresh_all(2.024))
        with self.assertRaisesRegex(ValueError,'20ms'):
            p.feedback(3,feedback(3,2.,1),2.024)
        p.feedback(3,feedback(3,2.025,3),2.026)
        self.assertEqual(p.samples[3]['feedback_count'],3)
        p.armed=2.026
        with self.assertRaisesRegex(ValueError,'20ms'):
            p.feedback(3,feedback(3,2.027,4),2.05)

    def test_expired_active_or_emergency_feedback_is_never_startup(self):
        for active,emergency in ((True,False),(False,True)):
            p=ACProof(config(),1.);r=feedback(3,2.,1);r['target_active']=active
            if emergency:p.abort(2.001,'test startup abort')
            with self.assertRaisesRegex(ValueError,'20ms'):p.feedback(3,r,2.03)
            self.assertEqual(p.startup_feedback_discarded[3]['count'],0)

    def test_expired_raw_disabled_startup_after_fresh_never_qualifies(self):
        p=ACProof(config(),1.)
        def compact(t,status=0):
            return dict(can_id=0,received_steady=round(t*1e9),length=8,fd=False,error=False,
                        extended=False,rtr=False,data=[3|(status<<4),128,0,127,247,255,23,22])
        p.rx(compact(2.),2.001)
        before=copy.deepcopy(p.off.raw_latest)
        p.rx(compact(2.002),2.025)
        self.assertEqual(p.off.raw_latest,before)
        self.assertEqual(p.initial_raw_discarded[3]['count'],1)
        with self.assertRaisesRegex(ValueError,'20ms'):p.rx(compact(2.003,1),2.026)
        p.armed=2.027
        with self.assertRaisesRegex(ValueError,'20ms'):p.rx(compact(2.004),2.028)

    def test_only_bound_legacy_readonly_capability_is_allowed_while_active(self):
        p=ACProof(config(),1.);p.armed=1.1
        source=p.c['legacy_witness']['controller_source']
        for axis in (1,2):
            p.control(axis,dict(kind=4,client_id=source),2.)
            p.reply(axis,dict(kind=4,client_id=source),2.)
        self.assertEqual(p.legacy_capability_traffic['requests'],{1:1,2:1,3:0})
        self.assertFalse(p.capabilities.ready(2.))
        for client,kind in [(source,2),(source,5),('foreign',4),('a',4)]:
            with self.assertRaises(ValueError):
                p.control(1,dict(kind=kind,client_id=client,operation=1),2.)
        with self.assertRaises(ValueError):p.target(1,target(4,2.,source),2.)

    def test_emergency_feedback_recovery_keeps_failure_and_tail_gap(self):
        p=ACProof(config(),1.);p.armed=1.1
        p.feedback(2,feedback(2,2.,10),2.)
        p.dispatch('feedback',2,feedback(2,2.002,12),2.002)
        failure=p.failure
        self.assertIn('gap',failure)
        self.assertEqual(p.samples[2]['feedback_count'],10)
        p.abort(2.003,failure)
        p.feedback(2,feedback(2,2.004,13),2.004)
        self.assertEqual(p.failure,failure)
        self.assertEqual(p.samples[2]['feedback_count'],13)
        self.assertEqual(len(p.off.axes[2]['delivered']),1)
        self.assertIsNone(p.off.axes[2]['matched'])  # Fresh typed alone is no off proof.
        self.assertEqual(p.emergency_feedback_gaps[0]['before'][0],10)
        for count,stamp in [(13,2.006),(12,2.006),(14,2.003)]:
            with self.assertRaisesRegex(ValueError,'replay'):
                p.feedback(2,feedback(2,stamp,count),2.007)
        with self.assertRaisesRegex(ValueError,'20ms'):
            p.feedback(2,feedback(2,2.004,14),2.025)
        p.off.tail_started=2.005
        p.feedback(2,feedback(2,2.008,15),2.008)
        self.assertIn('gap during disabled tail',p.off.failure)
        self.assertEqual(p.failure,failure)

    def test_initial_raw_cohort_is_not_guard_or_off_evidence(self):
        p=ACProof(config(),1.)
        old=wire('017fff7ff7ff1716',1.001,0)
        p.rx(old,1.1)
        self.assertEqual(p.initial_raw_discarded[1]['count'],1)
        self.assertNotIn(1,p.off.raw_latest)
        current=wire('017fff7ff7ff1716',1.101,0)
        p.rx(current,1.102)
        with self.assertRaisesRegex(ValueError,'20ms'):p.rx(old,1.103)
        p=ACProof(config(),1.)
        with self.assertRaisesRegex(ValueError,'20ms'):p.rx(wire('117fff7ff7ff1716',1.001,0),1.1)
        p=ACProof(config(),1.);p.armed=1.002
        with self.assertRaisesRegex(ValueError,'20ms'):p.rx(old,1.1)


if __name__ == '__main__':
    unittest.main()
