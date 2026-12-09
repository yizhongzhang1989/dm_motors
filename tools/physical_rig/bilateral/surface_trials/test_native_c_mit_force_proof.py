import copy,unittest
import native_mit_force_plan as plan
from native_c_mit_force_proof import CForceProof
from native_a_damping_proof import FC,FD,ZERO

class CForceTest(unittest.TestCase):
    def ready(self):
        p=CForceProof('c');p.feedback(999_000_000,0,1.);p.arm(1.)
        p.frame(ZERO,1_001_000_000,1.0011);p.frame(FC,1_002_000_000,1.0021)
        p.feedback(1_003_000_000,1,1.0031);p.begin(plan.definition(1.007,'c'),1.004);return p
    def msg(self,s):
        ns=round((1.007+(s-1)*.01)*1e9)
        return dict(client_id='c',token='',request_id=0,sequence=s,valid_for=.03,hold_until_lease_expiry=False,
                    header=dict(stamp=dict(sec=ns//10**9,nanosec=ns%10**9)),target=plan.target(s))
    def source(self,p,s):
        now=1.007+(s-1)*.01+.0001;p.source_message(self.msg(s),now,round(now*1e9))
    def wires(self,p,s):
        for i in range(5):
            at=1.007+(s-1)*.01+.001+i*.002
            p.frame(plan.wire(s),round(at*1e9),at+.0001)
            p.feedback(round((at+.0002)*1e9),1,at+.0003)
    def complete(self,p):
        for s in range(1,94):self.source(p,s);self.wires(p,s)
        p.stop_fence(1.942);p.frame(FD,1_943_000_000,1.9431);p.feedback(1_944_000_000,0,1.9441)
    def test_all_force_phases_and_stop_have_raw_source_evidence(self):
        p=self.ready();self.complete(p);self.assertTrue(p.complete_edges());self.assertEqual(p.wire_count,465)
        self.assertTrue(p.completed()['protocol_completed']);self.assertFalse(p.completed()['actual_moving_withdrawal_proven'])
        p.closed(1.945)
    def test_ttl_neutral_cannot_count_as_stop_or_normal_completion(self):
        p=self.ready();self.source(p,1);self.wires(p,1)
        p.feedback(1_028_000_000,1,1.0281)
        with self.assertRaisesRegex(RuntimeError,'explicit STOP'):p.tick(1.0282)
        with self.assertRaises(RuntimeError):p.frame(ZERO,1_029_000_000,1.0291)
        self.assertIsNone(p.fd_ns);self.assertIsNone(p.off_ns)
        p.stop_fence(1.03,emergency=True);p.frame(FD,1_031_000_000,1.0311);p.feedback(1_032_000_000,0,1.0321)
        with self.assertRaises(RuntimeError):p.completed()
    def test_changed_tuple_source_and_schedule_are_rejected(self):
        for key,value in [('mode',4),('kp',1.),('kd',3.),('torque',0.),('velocity',.1),('current_ratio',.06)]:
            p=self.ready();m=self.msg(1);m['target'][key]=value
            with self.assertRaises(RuntimeError):p.source_message(m,1.0071,1_007_100_000)
        for key,value in [('client_id','other'),('token','lease'),('request_id',1),('valid_for',.06),('sequence',2),('hold_until_lease_expiry',True)]:
            p=self.ready();m=self.msg(1);m[key]=value
            with self.assertRaises(RuntimeError):p.source_message(m,1.0071,1_007_100_000)
        p=self.ready();m=self.msg(1);m['header']['stamp']['nanosec']+=6_000_000
        with self.assertRaises(RuntimeError):p.source_message(m,1.0131,1_013_100_000)
    def test_outer_wire_rejects_gain_change_and_absent_source(self):
        p=self.ready();b=bytearray(plan.wire(1));b[4]=1
        with self.assertRaises(RuntimeError):p.frame(b,1_008_000_000,1.0081)
        p=self.ready();p.frame(plan.wire(4),1_038_000_000,1.0381)
        with self.assertRaisesRegex(RuntimeError,'matching force source'):p._join(1.059)
    def test_callback_reordering_requires_real_matching_source(self):
        p=self.ready();p.frame(plan.wire(1),1_008_000_000,1.0081);self.assertTrue(p.pending_wire)
        self.source(p,1);self.assertFalse(p.pending_wire)
    def test_stale_peak_is_not_allowed_past_withdrawal(self):
        p=self.ready()
        for s in range(1,25):self.source(p,s);self.wires(p,s)
        at=1.007+23*.01+.006
        with self.assertRaisesRegex(RuntimeError,'stale source'):p.frame(plan.wire(23),round(at*1e9),at+.0001)
    def test_missing_withdrawal_edge_cannot_qualify(self):
        p=self.ready()
        for s in range(1,94):
            self.source(p,s)
            if s!=24:self.wires(p,s)
        p.stop_fence(1.942);p.frame(FD,1_943_000_000,1.9431);p.feedback(1_944_000_000,0,1.9441)
        with self.assertRaisesRegex(RuntimeError,'raw proof'):p.completed()
    def test_early_normal_stop_and_restart_are_rejected(self):
        p=self.ready();p.stop_fence(1.05)
        with self.assertRaisesRegex(RuntimeError,'declared force window'):p.frame(FD,1_051_000_000,1.0511)
        p=self.ready();self.complete(p)
        with self.assertRaises(RuntimeError):p.frame(plan.wire(93),1_945_000_000,1.9451)
        with self.assertRaises(RuntimeError):p.feedback(1_946_000_000,1,1.9461)
