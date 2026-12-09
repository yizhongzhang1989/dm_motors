import math,struct,unittest
from native_mode4_activation_proof import HoldProof,FD,FC,POSITION_BIN


def feedback(axis=3,status=0,pc=62000,velocity=0.,torque=0.):
    v=round((velocity+50)*4095/100);t=round((torque+10)*4095/20)
    return bytes([axis|(status<<4),pc>>8,pc&255,v>>4,((v&15)<<4)|(t>>8),t&255,25,25])


class TestHoldProof(unittest.TestCase):
    def setup_proof(self):
        p=HoldProof()
        for a in(1,2,3):p.frame('RX',0,feedback(a),10**9+a,1.001)
        p.watching=True;p.arm(1.002,11.2296)
        return p

    def active(self):
        p=self.setup_proof();target=struct.pack('<fHH',11.2296,2,600)
        p.frame('TX',0x303,target,1003000000,1.003)
        p.frame('TX',0x303,FC,1004000000,1.004)
        p.frame('TX',0x303,target,1005000000,1.005)
        return p

    def test_normal_expiry_and_independent_disabled_confirmation(self):
        p=self.active()
        for k in range(1,62):
            now=1.004+k*.002
            if k==60:p.frame('TX',0x303,FD,int(now*1e9),now)
            for a in(1,2,3):p.frame('RX',0,feedback(a,int(a==3 and k<60)),int(now*1e9)+a,now+.00001)
            p.tick(now+.00001)
        self.assertEqual(p.enable_count,1);self.assertTrue(p.seen_enabled)
        self.assertGreater(p.coff,p.fd);self.assertEqual((p.targets_before,p.targets_after),(1,1))

    def test_reject_bad_target_fields(self):
        for q,v,i in[(0.,2,600),(math.nan,2,600),(11.2296,0,600),(11.2296,5,600),(11.2296,2,0),(11.2296,2,601)]:
            with self.subTest(q=q,v=v,i=i),self.assertRaises(RuntimeError):
                self.setup_proof().frame('TX',0x303,struct.pack('<fHH',q,v,i),1003000000,1.003)

    def test_reject_historical_overspeed_and_other_physical_violations(self):
        for kw in[dict(velocity=.207570),dict(torque=.81),dict(pc=62008),dict(status=2),dict(axis=1,status=1)]:
            with self.subTest(**kw),self.assertRaises(RuntimeError):
                self.active().frame('RX',0,feedback(**kw),1006000000,1.006)

    def test_reject_unknown_writes_and_nonmode4_outputs(self):
        for can_id,data in[(3,FC),(1,bytes(8)),(2047,bytes([2,0,85,10,4,0,0,0])),
                            (2047,bytes([3,0,85,9,0,0,0,0])),(2047,bytes([3,0,85,32,0,0,0,0])),
                            (0x303,bytes([255]*7+[254]))]:
            with self.subTest(id=can_id,data=data),self.assertRaises(RuntimeError):
                self.setup_proof().frame('TX',can_id,data,1003000000,1.003)

    def test_order_repetition_and_stop_retirement(self):
        p=self.setup_proof()
        with self.assertRaises(RuntimeError):p.frame('TX',0x303,FC,1003000000,1.003)
        p=self.active()
        with self.assertRaises(RuntimeError):p.frame('TX',0x303,FC,1006000000,1.006)
        p.frame('TX',0x303,FD,1007000000,1.007)
        with self.assertRaises(RuntimeError):p.frame('TX',0x303,struct.pack('<fHH',11.2296,2,600),1008000000,1.008)
        p.frame('RX',0,feedback(),1009000000,1.009001)
        with self.assertRaises(RuntimeError):p.frame('RX',0,feedback(status=1),1010000000,1.010)

    def test_callback_age_gap_and_deadlines(self):
        p=self.active()
        with self.assertRaises(RuntimeError):p.frame('RX',0,feedback(),1006000000,1.03)
        p=self.active()
        with self.assertRaises(RuntimeError):p.tick(1.03)
        p=self.active();p.watching=False
        with self.assertRaises(RuntimeError):p.tick(1.18)
        p=self.active();p.watching=False;p.frame('TX',0x303,FD,1010000000,1.01)
        with self.assertRaises(RuntimeError):p.tick(1.061)

    def test_mode_writes_require_disabled_and_no_active_epoch(self):
        p=self.setup_proof()
        with self.assertRaises(RuntimeError):p.frame('TX',2047,bytes([3,0,85,10,4,0,0,0]),1003000000,1.003)
        p=HoldProof()
        for a in(1,2,3):p.frame('RX',0,feedback(a),1000000000+a,1.001)
        p.frame('TX',2047,bytes([3,0,85,10,4,0,0,0]),1002000000,1.002)
        p.frame('TX',2047,bytes([3,0,85,10,1,0,0,0]),1003000000,1.003)
        self.assertEqual([v['mode']for v in p.mode_writes],[4,1])

    def test_tail_uses_each_axis_acquisition_time(self):
        p=HoldProof();p.begin_tail(1.)
        for a in(1,2,3):p.frame('RX',0,feedback(a),1000000000+a*1000,1.001)
        for a in(1,2,3):p.frame('RX',0,feedback(a),5999999000+a*1000,6.001)
        self.assertLess(p.tail_span(6.001),5.)
        for a in(1,2,3):p.frame('RX',0,feedback(a),6002000000+a*1000,6.003)
        self.assertGreaterEqual(p.tail_span(6.003),5.)

    def test_expiry_inhibition_is_bounded_by_actual_FD_not_a_fault_bypass(self):
        p=self.active();s=dict(host_fault=False,device_fault=False,output_inhibited=True,
            mode=4,error='command publisher timeout',target_active=False,task_active=False,phase=3,status=1)
        with self.assertRaises(RuntimeError):p.check_state_flags(3,s,1.01)
        p.frame('TX',0x303,FD,1010000000,1.01);p.check_state_flags(3,s,1.011)
        for change in[dict(host_fault=True),dict(device_fault=True),dict(mode=1),dict(error='unexpected enable'),
                      dict(target_active=True),dict(task_active=True),dict(phase=2)]:
            with self.subTest(**change),self.assertRaises(RuntimeError):p.check_state_flags(3,dict(s,**change),1.011)
        with self.assertRaises(RuntimeError):p.check_state_flags(1,s,1.011)
        with self.assertRaises(RuntimeError):p.check_state_flags(3,s,1.061)
        with self.assertRaises(RuntimeError):p.check_state_flags(3,dict(s,phase=0,status=0),1.011)
        p.frame('RX',0,feedback(),1012000000,1.012001)
        p.check_state_flags(3,dict(s,phase=0,status=0),1.013)


if __name__=='__main__':unittest.main(verbosity=2)
