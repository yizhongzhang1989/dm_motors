"""Retained raw evidence must expose loss, overflow, replay and corruption."""
import hashlib
from pathlib import Path
import tempfile
import unittest
from ac_raw_capture import Capture, decode_capture, PACKET, MAGIC, RECORD_SIZE


def packet(seq=1):
    return PACKET.pack(MAGIC,seq,123456+seq,456789+seq,0,0,8,8,0,b'\x01\xc0\x15\x7f\xf7\xff\x17\x16')


class CaptureTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name)/'raw.bin'
    def tearDown(self):
        self.tmp.cleanup()
    def test_roundtrip_has_no_live_filesystem_write(self):
        c=Capture(self.path,2);c.append(packet(),100);c.append(packet(2),200)
        self.assertFalse(self.path.exists())
        r=c.finish();rows=decode_capture(r,'RX')
        self.assertEqual(self.path.stat().st_size,2*RECORD_SIZE)
        self.assertEqual([x['host_ns']for x in rows],[100,200])
        self.assertEqual(rows[1]['received_steady'],123458)
        self.assertEqual(rows[0]['data_hex'],'01c0157ff7ff1716')
    def test_capacity_failure_preserves_prefix_and_is_unqualified(self):
        c=Capture(self.path,1);c.append(packet(),100)
        with self.assertRaisesRegex(ValueError,'capacity'):c.append(packet(2),200)
        r=c.finish();self.assertEqual(r['records'],1);self.assertFalse(r['complete'])
        with self.assertRaises(ValueError):decode_capture(r,'RX')
    def test_sequence_gap_and_duplicate_rejected(self):
        for seq in(1,3):
            path=self.path.with_name(f'{seq}.bin');c=Capture(path,2);c.append(packet(),100)
            with self.assertRaisesRegex(ValueError,'sequence'):c.append(packet(seq),200)
            self.assertFalse(c.finish()['complete'])
    def test_observed_clock_replay_rejected(self):
        c=Capture(self.path,2);c.append(packet(),100)
        with self.assertRaisesRegex(ValueError,'clock'):c.append(packet(2),100)
        self.assertFalse(c.finish()['complete'])
    def test_truncation_and_corruption_rejected(self):
        c=Capture(self.path,1);c.append(packet(),100);r=c.finish();data=self.path.read_bytes()
        for bad in(data[:-1],bytes([data[0]^1])+data[1:]):
            self.path.write_bytes(bad)
            with self.assertRaises(ValueError):decode_capture(r,'TX')
    def test_rehashed_bad_sequence_still_rejected(self):
        c=Capture(self.path,1);c.append(packet(),100);r=c.finish()
        data=self.path.read_bytes()[:8]+packet(2);self.path.write_bytes(data);r['sha256']=hashlib.sha256(data).hexdigest()
        with self.assertRaisesRegex(ValueError,'sequence'):decode_capture(r,'RX')
    def test_existing_file_not_overwritten(self):
        self.path.write_bytes(b'prior')
        with self.assertRaises(ValueError):Capture(self.path)
        self.assertEqual(self.path.read_bytes(),b'prior')


if __name__=='__main__':unittest.main()
