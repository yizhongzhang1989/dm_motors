import struct
import unittest

from native_speed_gain_witness import SpeedGainWitness
from native_mode4_speed_gain import CANDIDATE,ORIGINAL
from test_native_mode4_move import feedback


class SpeedGainWitnessTest(unittest.TestCase):
    def prepared(self):
        p=SpeedGainWitness('test')
        p.mode_writes=[dict(mode=4,ns=1_000_000_000)]
        p.maintenance=dict(mode=4,start=1.,deadline=1.5,write_ns=1_000_000_000,
                           readback_ns=1_000_500_000,strict_since=1.001)
        for a in(1,2,3):p.frame('RX',0,feedback(a),1_001_000_000+a,1.0011)
        return p

    def query_reply(self,p,raw=CANDIDATE,ns=1_002_000_000):
        p.frame('TX',2047,bytes([3,0,51,25,0,0,0,0]),ns,ns*1e-9+.0001)
        p.frame('RX',0,bytes([3,0,51,25])+struct.pack('<I',raw),ns+1_000_000,ns*1e-9+.0011)

    def test_each_mode_preparation_requires_new_independent_read(self):
        p=self.prepared();self.query_reply(p);p.verify_speed_gain(1.004)
        p.mode_writes.append(dict(mode=1,ns=1_004_000_000))
        with self.assertRaisesRegex(RuntimeError,'actual query/reply'):p.verify_speed_gain(1.005)
        self.query_reply(p,ns=1_005_000_000);p.verify_speed_gain(1.007)
        self.assertEqual(p.summary()['speed_gain_expected'],CANDIDATE)

    def test_missing_duplicate_wrong_and_stale_readbacks_fail(self):
        for fault in('missing','duplicate','wrong','stale'):
            with self.subTest(fault=fault):
                p=self.prepared()
                if fault!='missing':self.query_reply(p,ORIGINAL if fault=='wrong'else CANDIDATE)
                if fault=='duplicate':self.query_reply(p,ns=1_004_000_000)
                with self.assertRaisesRegex(RuntimeError,'Speed gain'):p.verify_speed_gain(1.6 if fault=='stale'else 1.007)

    def test_reply_without_wire_request_cannot_arm(self):
        p=self.prepared()
        p.frame('RX',0,bytes([3,0,51,25])+struct.pack('<I',CANDIDATE),1_003_000_000,1.0031)
        with self.assertRaisesRegex(RuntimeError,'Speed gain'):p.arm(1.004,11.2)

    def test_active_or_unacknowledged_parameter_read_is_rejected(self):
        for fault in('active','no_maintenance'):
            p=self.prepared()
            if fault=='active':p.latest[3]['status']=1
            else:p.maintenance=None
            with self.subTest(fault=fault),self.assertRaisesRegex(RuntimeError,'disabled maintenance'):
                p.frame('TX',2047,bytes([3,0,51,25,0,0,0,0]),1_002_000_000,1.0021)

    def test_other_axis_and_all_speed_gain_writes_are_rejected(self):
        for data in(bytes([1,0,51,25,0,0,0,0]),bytes([3,0,85,25])+struct.pack('<I',CANDIDATE)):
            with self.assertRaises(RuntimeError):self.prepared().frame('TX',2047,data,1_002_000_000,1.0021)


if __name__=='__main__':unittest.main()
