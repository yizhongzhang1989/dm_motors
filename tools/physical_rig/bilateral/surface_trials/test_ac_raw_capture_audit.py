"""Interior raw loss must fail even with a continuous local helper sequence."""
import unittest
from ac_raw_capture_audit import match_window


def data():
    wire=[];feedback=[]
    raw=bytes.fromhex('01c0157ff7ff1716')
    for i in range(12):
        ns=1_000_000_000+i*2_000_000
        for a in(1,2,3):
            b=bytes([a])+raw[1:]
            wire.append(dict(kind='RX',can_id=0,data_hex=b.hex(),received_steady=ns,length=8,fd=False,error=False,extended=False,rtr=False))
            feedback.append(dict(axis=a,receive_time=ns*1e-9,feedback_count=100+i,
                target_active=False,native_position=-12.5+0xc015*25/65535,
                velocity=-50+2047*100/4095,torque=-10+2047*20/4095,
                mos_temperature=23,rotor_temperature=22))
    return wire,feedback


class WindowTest(unittest.TestCase):
    def test_complete_match(self):
        w,f=data();r=match_window(w,f,1.003,1.019)
        self.assertTrue(all(x['all_disabled']for x in r['axes'].values()))
    def test_missing_interior_raw_frame_rejected(self):
        w,f=data();del w[15]
        with self.assertRaisesRegex(ValueError,'Unmatched protected'):match_window(w,f,1.003,1.019)
    def test_packet_after_closed_endpoint_is_not_required(self):
        w,f=data();w=[r for r in w if r['received_steady']<=1_019_000_000]
        r=match_window(w,f,1.003,1.019);self.assertEqual(r['axes']['1']['samples'],9)
    def test_frame_error_rejected(self):
        w,f=data();w[15]['error']=True
        with self.assertRaisesRegex(ValueError,'Malformed'):match_window(w,f,1.003,1.019)
    def test_payload_mismatch_rejected(self):
        w,f=data();f[15]['torque']+=.01
        with self.assertRaisesRegex(ValueError,'payload differs'):match_window(w,f,1.003,1.019)
    def test_typed_sequence_loss_rejected(self):
        w,f=data();del f[15]
        with self.assertRaisesRegex(ValueError,'count/time gap'):match_window(w,f,1.003,1.019)
    def test_active_tail_not_reported_disabled(self):
        w,f=data();w[15]['data_hex']='11'+w[15]['data_hex'][2:]
        r=match_window(w,f,1.003,1.019);self.assertFalse(r['axes']['1']['all_disabled'])


if __name__=='__main__':unittest.main()
