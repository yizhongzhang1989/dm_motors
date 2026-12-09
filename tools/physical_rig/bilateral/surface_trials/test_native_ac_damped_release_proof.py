import copy,struct,unittest
from native_ac_damped_release_proof import JointProof
import native_a_damping_proof as a
from test_native_mode4_move import feedback


class JointDampingTest(unittest.TestCase):
    damping=1

    def frame(self,p,kind,can_id,data,ns,now):
        p.frame(kind,can_id,data,ns,now+.00001)

    def ready(self,active=True):
        p=JointProof('joint',self.damping)
        for axis in(1,2,3):self.frame(p,'RX',0,feedback(axis),1_000_000_000+axis,1.001)
        p.mode_writes=[dict(mode=4,ns=1_000_100_000)]
        self.frame(p,'TX',2047,bytes([3,0,51,26,0,0,0,0]),1_002_000_000,1.002)
        self.frame(p,'RX',0,bytes([3,0,51,26,0,0,0,0]),1_003_000_000,1.003)
        p.arm(1.004,11.2296);p.watching=True
        if active:
            self.frame(p,'TX',1,a.FC,1_005_000_000,1.005)
            self.source(p,1,1.006)
            self.frame(p,'TX',1,p.a.wire,1_007_000_000,1.007)
            self.frame(p,'RX',0,feedback(1,1),1_008_000_000,1.008)
        return p

    def source(self,p,seq,t):
        ns=round(t*1e9)
        msg=dict(client_id='joint',token='',request_id=0,valid_for=.03,sequence=seq,
            hold_until_lease_expiry=False,header=dict(stamp=dict(sec=ns//10**9,nanosec=ns%10**9)),target=copy.deepcopy(p.a.target))
        p.a.source_message(msg,t+.0001,ns+100000)

    def test_C_requires_A_source_wire_and_enabled_feedback(self):
        for active in(False,True):
            p=self.ready(active)
            if not active:
                with self.assertRaisesRegex(RuntimeError,'confirmed A damping'):
                    self.frame(p,'TX',771,struct.pack('<fHH',p.anchor,2,600),1_009_000_000,1.009)
            else:
                self.frame(p,'TX',771,struct.pack('<fHH',p.anchor,2,600),1_009_000_000,1.009)
                self.frame(p,'TX',771,a.FC,1_010_000_000,1.010)
                self.assertEqual(p.enable_count,1)

    def test_bounds_B_disable_and_non_damping_commands_remain_enforced(self):
        for axis,kw in [(1,dict(status=1,velocity=.10989)),(3,dict(status=1,torque=.81)),(2,dict(status=1))]:
            p=self.ready()
            with self.subTest(axis=axis),self.assertRaises(RuntimeError):
                self.frame(p,'RX',0,feedback(axis,**kw),1_009_000_000,1.009)
        p=self.ready()
        for method in (p.configure_velocity_comparison,p.configure_endpoint_dwell):
            with self.assertRaises(RuntimeError):method()
        with self.assertRaises(RuntimeError):self.frame(p,'TX',1,a.ZERO,1_009_000_000,1.009)

    def test_early_A_stop_fails_but_fault_stop_can_close_both_axes(self):
        p=self.ready()
        with self.assertRaisesRegex(RuntimeError,'early A STOP'):self.frame(p,'TX',1,a.FD,1_009_000_000,1.009)
        p=self.ready();p.fail('injected source loss');p.seal_a(1.009)
        self.frame(p,'TX',1,a.FD,1_010_000_000,1.010)
        for axis in(1,2,3):self.frame(p,'RX',0,feedback(axis),1_011_000_000+axis,1.0111)
        self.assertTrue(p.fresh_off(1.012));p.a.closed(1.012)
        self.assertEqual(p.failure,'injected source loss')

    def test_five_seconds_after_C_off_then_A_stop_then_all_off(self):
        p=self.ready()
        self.frame(p,'TX',771,struct.pack('<fHH',p.anchor,2,600),1_009_000_000,1.009)
        self.frame(p,'TX',771,a.FC,1_010_000_000,1.010)
        self.frame(p,'TX',771,a.FD,1_011_000_000,1.011)
        for axis in(1,2,3):self.frame(p,'RX',0,feedback(axis,int(axis==1)),1_012_000_000+axis,1.0121)
        with self.assertRaises(RuntimeError):p.seal_a(1.013,normal=True)
        with self.assertRaises(RuntimeError):p.begin_maintenance(1.013,1)
        for seq in range(2,503):
            t=1.006+(seq-1)*.01;self.source(p,seq,t)
            self.frame(p,'TX',1,p.a.wire,round((t+.001)*1e9),t+.001)
            for axis in(1,2,3):self.frame(p,'RX',0,feedback(axis,int(axis==1)),round((t+.002)*1e9)+axis,t+.0021)
            p.tick(t+.0021)
        now=t+.003;self.assertTrue(p.a_tail_ready(now));self.assertFalse(p.fresh_off(now))
        p.seal_a(now,normal=True);self.frame(p,'TX',1,a.FD,round((now+.001)*1e9),now+.001)
        for axis in(1,2,3):self.frame(p,'RX',0,feedback(axis),round((now+.002)*1e9)+axis,now+.0021)
        p.a.closed(now+.003);self.assertTrue(p.fresh_off(now+.003))
        self.assertIsNone(p.failure)

    def test_missing_A_source_cannot_be_hidden_by_fresh_C_feedback(self):
        p=self.ready()
        for axis in(1,2,3):self.frame(p,'RX',0,feedback(axis,int(axis==1)),1_012_000_000+axis,1.0121)
        for axis in(1,2,3):self.frame(p,'RX',0,feedback(axis,int(axis==1)),1_025_000_000+axis,1.0251)
        with self.assertRaisesRegex(RuntimeError,'explicit STOP'):p.tick(1.0262)


class JointDampingThreeTest(JointDampingTest):
    damping=3


if __name__=='__main__':unittest.main()
