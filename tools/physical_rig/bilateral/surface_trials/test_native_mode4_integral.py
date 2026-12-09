import struct
import unittest
from native_mode4_move_proof import MoveProof,FC
from test_native_mode4_move import feedback

class IntegralReadTest(unittest.TestCase):
    def ready(self):
        p=MoveProof();p.configure_integral_comparison()
        for a in(1,2,3):p.frame('RX',0,feedback(a),1_000_000_000+a,1.001)
        p.mode_writes=[dict(mode=4,ns=1_000_100_000)]
        return p

    def query(self,p,ns=1_002_000_000):p.frame('TX',2047,bytes([3,0,51,26,0,0,0,0]),ns,ns*1e-9)
    def reply(self,p,raw=0,ns=1_003_000_000):p.frame('RX',0,bytes([3,0,51,26])+struct.pack('<I',raw),ns,ns*1e-9)

    def test_matching_independent_read_required_by_arm(self):
        p=self.ready()
        with self.assertRaisesRegex(RuntimeError,'one raw'):p.arm(1.004,11.2)
        self.query(p);self.reply(p);p.arm(1.004,11.2)

    def test_wrong_missing_duplicate_or_stale_read_rejected(self):
        for case in('wrong','missing','duplicate','stale'):
            p=self.ready();self.query(p)
            if case!='missing':self.reply(p,990057071 if case=='wrong'else 0)
            if case=='duplicate':self.reply(p,ns=1_003_100_000)
            with self.subTest(case=case),self.assertRaises(RuntimeError):p.verify_integral(1.6 if case=='stale'else 1.004)

    def test_callback_order_can_differ_but_wire_order_cannot(self):
        p=self.ready();self.reply(p);self.query(p);p.verify_integral(1.004)
        p=self.ready();self.query(p,1_004_000_000);self.reply(p)
        with self.assertRaises(RuntimeError):p.verify_integral(1.005)

    def test_no_new_writes_or_active_parameter_queries(self):
        p=self.ready();self.query(p);self.reply(p);p.arm(1.004,11.2)
        p.frame('TX',771,struct.pack('<fHH',11.2,2,600),1_005_000_000,1.005)
        p.frame('TX',771,FC,1_006_000_000,1.006)
        with self.assertRaises(RuntimeError):self.query(p,1_007_000_000)
        with self.assertRaises(RuntimeError):p.frame('TX',2047,bytes([3,0,85,26,0,0,0,0]),1_008_000_000,1.008)

    def test_default_and_slow_profiles_do_not_gain_permission(self):
        with self.assertRaises(RuntimeError):MoveProof(3.2).configure_integral_comparison()
        p=MoveProof()
        with self.assertRaises(RuntimeError):self.query(p)

if __name__=='__main__':unittest.main()
