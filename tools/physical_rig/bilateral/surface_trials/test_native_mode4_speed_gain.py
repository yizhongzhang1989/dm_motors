import struct
import unittest
from native_mode4_speed_gain import GainProof,READS,EXPECTED,ORIGINAL,CANDIDATE,transaction
from native_mode4_move_proof import FC
from test_native_mode4_move import feedback

class GainTest(unittest.TestCase):
    class IO:
        def __init__(self,ki=ORIGINAL):self.values={**EXPECTED,10:1,25:ki};self.writes=[];self.corrupt=False
        def read(self):return dict(self.values)
        def write(self,raw):self.writes.append(raw);self.values[25]=raw if not self.corrupt else ORIGINAL
    def test_apply_restore_and_idempotent_restoration(self):
        io=self.IO();self.assertTrue(transaction(io,'apply')['wrote']);self.assertEqual(io.values[25],CANDIDATE)
        self.assertTrue(transaction(io,'restore')['wrote']);self.assertFalse(transaction(io,'restore')['wrote'])
        self.assertEqual(io.writes,[CANDIDATE,ORIGINAL])
    def test_baseline_or_unrelated_change_prevents_write(self):
        for rid in READS:
            io=self.IO();io.values[rid]+=1
            with self.subTest(rid=rid),self.assertRaises(RuntimeError):transaction(io,'apply')
            self.assertFalse(io.writes)
    def test_mismatched_readback_remains_failure(self):
        io=self.IO();io.corrupt=True
        with self.assertRaises(RuntimeError):transaction(io,'apply')
    def ready(self):
        p=GainProof('apply')
        for a in(1,2,3):p.frame('RX',0,feedback(a),1_000_000_000+a,1.001)
        p.begin_gain_phase(1.001);p.write_admitted=True;return p
    def test_only_one_exact_C25_write_is_allowed(self):
        p=self.ready();d=bytes([3,0,85,25])+struct.pack('<I',CANDIDATE);p.frame('TX',2047,d,1_002_000_000,1.002)
        with self.assertRaises(RuntimeError):p.frame('TX',2047,d,1_003_000_000,1.003)
        for rid,axis,raw in[(26,3,0),(25,1,CANDIDATE),(25,3,ORIGINAL),(10,3,1)]:
            with self.subTest(rid=rid,axis=axis,raw=raw),self.assertRaises(RuntimeError):
                self.ready().frame('TX',2047,bytes([axis,0,85,rid])+struct.pack('<I',raw),1_002_000_000,1.002)
    def test_stale_active_and_unadmitted_writes_are_rejected(self):
        for state in('stale','active','unadmitted'):
            p=self.ready();now=1.06 if state=='stale'else 1.002
            if state=='active':p.latest[3]['status']=1
            if state=='unadmitted':p.write_admitted=False
            with self.subTest(state=state),self.assertRaises(RuntimeError):p.frame('TX',2047,bytes([3,0,85,25])+struct.pack('<I',CANDIDATE),round(now*1e9),now)
        with self.assertRaises(RuntimeError):self.ready().frame('RX',0,feedback(status=1),1_002_000_000,1.002)
    def test_control_and_flash_frames_are_forbidden(self):
        for cid,d in[(771,FC),(771,struct.pack('<fHH',11.2,2,600)),(2047,bytes([3,0,170,1,0,0,0,0]))]:
            with self.subTest(cid=cid),self.assertRaises(RuntimeError):self.ready().frame('TX',cid,d,1_002_000_000,1.002)

    def test_gain_grace_only_C_disabled_and_bounded(self):
        p=self.ready()
        self.assertTrue(p.maintenance_allows_age(3,1.03))
        self.assertFalse(p.maintenance_allows_age(1,1.03))
        p.latest[3]['status']=1
        self.assertFalse(p.maintenance_allows_age(3,1.03))
        with self.assertRaises(RuntimeError):p.tick(1.502)

    def test_gain_grace_cannot_survive_closed_phase(self):
        p=self.ready();p.gain_phase=None
        self.assertFalse(p.maintenance_allows_age(3,1.03))
        with self.assertRaises(RuntimeError):p.frame('TX',2047,bytes([3,0,85,25])+struct.pack('<I',CANDIDATE),1_002_000_000,1.002)

if __name__=='__main__':unittest.main()
