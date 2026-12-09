import copy,struct,unittest
from native_zero_speed_probe import ZeroSpeedProbe
from native_mode4_move_proof import FD
from test_native_mode4_move import feedback
import test_native_ac_damped_release_proof as joint_fixture

class ZeroProbeTest(unittest.TestCase):
    def prepared(self):
        p=ZeroSpeedProbe('zero')
        p.mode_writes=[dict(mode=4,ns=1_000_000_000)]
        p.maintenance=dict(mode=4,start=1.,deadline=1.5,write_ns=1_000_000_000,readback_ns=1_000_500_000,strict_since=1.001)
        for a in(1,2,3):p.frame('RX',0,feedback(a),1_001_000_000+a,1.0011)
        return p
    def read(self,p,value=0):
        p.frame('TX',2047,bytes([3,0,51,25,0,0,0,0]),1_002_000_000,1.0021)
        p.frame('RX',0,bytes([3,0,51,25])+struct.pack('<I',value),1_003_000_000,1.0031)
    def test_gain_is_zero_and_needs_one_fresh_read(self):
        p=self.prepared();self.read(p);p.verify_speed_gain(1.004)
        for fault in('missing','nonzero','repeated','stale'):
            p=self.prepared()
            if fault!='missing':self.read(p,997444414 if fault=='nonzero'else 0)
            if fault=='repeated':self.read(p)
            with self.subTest(fault=fault),self.assertRaises(RuntimeError):p.verify_speed_gain(1.6 if fault=='stale'else 1.004)
    def test_original_gain_requires_exact_original_raw_value(self):
        for value in (0,997444414,997444415):
            p=self.prepared();p.speed_gain_raw=997444414;self.read(p,value)
            if value==997444414:
                p.verify_speed_gain(1.004);self.assertEqual(p.summary()['speed_gain_expected'],997444414)
            else:
                with self.assertRaises(RuntimeError):p.verify_speed_gain(1.004)
    def test_unsupported_gain_is_rejected_before_observation(self):
        for value in (True,997444414.,1,-1,1001838702):
            with self.assertRaises(RuntimeError):ZeroSpeedProbe('bad',speed_gain_raw=value)
        self.assertEqual(ZeroSpeedProbe('original',speed_gain_raw=997444414).speed_gain_raw,997444414)
    def test_gain_read_cannot_run_active_or_unacknowledged(self):
        for fault in('active','maintenance'):
            p=self.prepared()
            if fault=='active':p.latest[3]['status']=1
            else:p.maintenance=None
            with self.assertRaises(RuntimeError):self.read(p)
    def test_reference_cannot_move_or_change_limits(self):
        p=ZeroSpeedProbe('zero');p.anchor=11.2;p.first_target=struct.pack('<fHH',11.2,2,600).hex()
        q=struct.unpack('<f',struct.pack('<f',11.2))[0]
        p.target_limits(q,2,600,1_000_000_000,1.)
        for q1,v,i in((q+.00001,2,600),(q,4,600),(q,2,599)):
            with self.assertRaises(RuntimeError):p.target_limits(q1,v,i,1_001_000_000,1.001)
        with self.assertRaises(RuntimeError):p.begin_release({},1.,'zero')
    def test_stop_window_and_independent_deadline(self):
        for delay in(.079,.080,.095,.101):
            p=ZeroSpeedProbe('zero');p.fc=1_000_000_000
            if .08<=delay<=.1:p.frame('TX',771,FD,round((1+delay)*1e9),1+delay)
            else:
                with self.subTest(delay=delay),self.assertRaises(RuntimeError):p.frame('TX',771,FD,round((1+delay)*1e9),1+delay)
        p=ZeroSpeedProbe('zero');p.fc=1_000_000_000;p.task_at=1.002;p.task_seen_at=1.003
        p.activation_deadlines(1.099)
        with self.assertRaises(RuntimeError):p.activation_deadlines(1.101)
    def test_fault_stop_is_immediate_and_cannot_claim_success(self):
        p=ZeroSpeedProbe('zero');p.fc=1_000_000_000;p.fail('injected failure')
        p.frame('TX',771,FD,1_010_000_000,1.01)
        with self.assertRaises(RuntimeError):p.completed_probe()

    def test_task_STOP_result_can_arrive_before_or_after_raw_STOP(self):
        event=dict(state=3,result=dict(success=False,message='STOP requested'))
        for first in('event','wire'):
            p=ZeroSpeedProbe('zero');p.fc=1_000_000_000;p.task_at=1.002;p.task_seen_at=1.003
            if first=='event':p.note_task_event(event,1.081)
            p.frame('TX',771,FD,1_080_500_000,1.0812)
            if first=='wire':p.note_task_event(event,1.0813)
            p.activation_deadlines(1.082)
            self.assertEqual(p.probe_terminal['event'],event)
        p=ZeroSpeedProbe('zero');p.fc=1_000_000_000;p.task_at=1.002;p.task_seen_at=1.003
        p.note_task_event(event,1.081)
        with self.assertRaisesRegex(RuntimeError,'raw STOP'):p.activation_deadlines(1.092)

    def test_early_unrelated_or_missing_task_termination_cannot_pass(self):
        for at,event in((1.04,dict(state=3,result=dict(success=False,message='STOP requested'))),
                         (1.081,dict(state=2,result=dict(success=True,message='completed'))),
                         (1.081,dict(state=3,result=dict(success=False,message='Task exceeded final tracking')))):
            p=ZeroSpeedProbe('zero');p.fc=1_000_000_000
            with self.assertRaises(RuntimeError):p.note_task_event(event,at)

class ZeroProbeJointTest(joint_fixture.JointDampingTest):
    damping=3
    def ready(self,active=True):
        # Reuse the original joint guard scenarios with this opt-in proof;
        # only the additional disabled C25=0 read is supplied before ARM.
        import native_a_damping_proof as a
        p=ZeroSpeedProbe('joint')
        for axis in(1,2,3):self.frame(p,'RX',0,feedback(axis),1_000_000_000+axis,1.001)
        p.mode_writes=[dict(mode=4,ns=1_000_100_000)]
        p.maintenance=dict(mode=4,start=1.,deadline=1.5)
        self.frame(p,'TX',2047,bytes([3,0,51,25,0,0,0,0]),1_001_100_000,1.0012)
        self.frame(p,'RX',0,bytes([3,0,51,25,0,0,0,0]),1_001_200_000,1.0013)
        p.maintenance=None
        self.frame(p,'TX',2047,bytes([3,0,51,26,0,0,0,0]),1_002_000_000,1.002)
        self.frame(p,'RX',0,bytes([3,0,51,26,0,0,0,0]),1_003_000_000,1.003)
        p.arm(1.004,11.2296);p.watching=True
        if active:
            self.frame(p,'TX',1,a.FC,1_005_000_000,1.005);self.source(p,1,1.006)
            self.frame(p,'TX',1,p.a.wire,1_007_000_000,1.007);self.frame(p,'RX',0,feedback(1,1),1_008_000_000,1.008)
        return p
    def test_five_seconds_after_C_off_then_A_stop_then_all_off(self):
        import native_a_damping_proof as a
        p=self.ready()
        self.frame(p,'TX',771,struct.pack('<fHH',p.anchor,2,600),1_009_000_000,1.009)
        self.frame(p,'TX',771,a.FC,1_010_000_000,1.010)
        p.task_at=1.012;p.task_seen_at=1.013
        for seq in range(2,511):
            t=1.006+(seq-1)*.01;self.source(p,seq,t)
            self.frame(p,'TX',1,p.a.wire,round((t+.001)*1e9),t+.001)
            if seq==10:self.frame(p,'TX',771,a.FD,round((t+.0015)*1e9),t+.0015)
            for axis in(1,2,3):
                self.frame(p,'RX',0,feedback(axis,int(axis==1 or(axis==3 and seq<10))),round((t+.002)*1e9)+axis,t+.0021)
            p.tick(t+.0021)
        now=t+.003;self.assertTrue(p.a_tail_ready(now))
        p.seal_a(now,normal=True);self.frame(p,'TX',1,a.FD,round((now+.001)*1e9),now+.001)
        for axis in(1,2,3):self.frame(p,'RX',0,feedback(axis),round((now+.002)*1e9)+axis,now+.0021)
        p.a.closed(now+.003);self.assertTrue(p.fresh_off(now+.003));self.assertIsNone(p.failure)

if __name__=='__main__':unittest.main()

class StationaryStopOrderTest(unittest.TestCase):
    def ready(self):
        from native_mode4_move import Observation
        o=Observation.__new__(Observation);o.p=ZeroSpeedProbe('order',speed_gain_raw=997444414)
        o.p.fc=1_000_000_000;o.pending_disabled_state=None;o.record=lambda *a:None
        d=dict(mode=4,phase=3,status=1,host_fault=False,device_fault=False,output_inhibited=False,
               target_active=False,task_active=False,active_source='',error='',feedback_receive_time=1.080)
        return o,d
    def test_state_leading_STOP_needs_raw_and_task_terminal(self):
        o,d=self.ready();self.assertTrue(o.check_state_flags(3,d,1.081))
        o.resolve_disabled_state(1.082);self.assertIsNotNone(o.pending_disabled_state)
        o.p.frame('TX',771,FD,1_080_500_000,1.082)
        o.resolve_disabled_state(1.083);self.assertIsNotNone(o.pending_disabled_state)
        o.p.note_task_event(dict(state=3,result=dict(success=False,message='STOP requested')),1.083)
        o.resolve_disabled_state(1.084);self.assertIsNone(o.pending_disabled_state)
    def test_missing_confirmation_keeps_original_ten_ms_deadline(self):
        for raw in (False,True):
            o,d=self.ready();o.check_state_flags(3,d,1.081)
            if raw:o.p.frame('TX',771,FD,1_080_500_000,1.082)
            with self.assertRaisesRegex(RuntimeError,'10ms'):o.resolve_disabled_state(1.092)
    def test_no_other_state_or_profile_gains_pending_permission(self):
        o,d=self.ready()
        for key,value in [('mode',1),('phase',2),('status',0),('host_fault',True),('device_fault',True),
                          ('output_inhibited',True),('target_active',True),('task_active',True),('active_source','foreign'),('error','fault')]:
            bad=dict(d);bad[key]=value
            self.assertFalse(o.p.pending_stop_state(bad,1.081),key)
        for at in (1.079,1.101):self.assertFalse(o.p.pending_stop_state(d,at))
        o.p.fail('prior fault');self.assertFalse(o.p.pending_stop_state(d,1.081))
