import struct
import unittest
from passive_observation_wire import PassiveObservationWire

IDENTITY=dict(master_id=0,direction=1.,software_offset=0.,pmax=12.5,vmax=50.,tmax=10.)


def row():
    return dict(profile='j4310_v12',direction=1.,software_offset=0.,mapping_p=12.5,mapping_v=50.,mapping_t=10.,
                tx_steady=100000000000,rx_steady=100001000000,completed_steady=100002000000,
                raw_value=struct.unpack('<I',struct.pack('<f',.125))[0],completed_count=1)


def frame(kind,data=None):
    r=row();return dict(can_id=2047 if kind=='tx'else 0,length=8,
        data=data or list(bytes.fromhex('0100335100000000')if kind=='tx'else bytes.fromhex('01003351')+struct.pack('<I',r['raw_value'])),
        received_steady=r[kind+'_steady'],fd=False,error=False,extended=False,rtr=False)


class PassiveWireTests(unittest.TestCase):
    def test_all_delivery_orders_require_both_raw_records(self):
        import itertools
        for order in itertools.permutations(('tx','rx','row')):
            p=PassiveObservationWire(IDENTITY)
            for i,kind in enumerate(order):
                p.observe(row())if kind=='row'else p.frame(kind,frame(kind))
                self.assertEqual(p.ready(row(),100.003),i==2)
            self.assertEqual(p.report()['joined'],1)

    def test_missing_raw_fails_and_never_enables(self):
        p=PassiveObservationWire(IDENTITY);p.observe(row());p.frame('rx',frame('rx'))
        self.assertFalse(p.ready(row(),100.003))
        with self.assertRaisesRegex(ValueError,'missing'):p.tick(100.023)

    def test_wrong_bits_mapping_and_replay_rejected(self):
        p=PassiveObservationWire(IDENTITY);p.observe(row());p.frame('tx',frame('tx'))
        bad=frame('rx');bad['data'][-1]^=1
        with self.assertRaisesRegex(ValueError,'RX bits'):p.frame('rx',bad)
        p=PassiveObservationWire(IDENTITY);bad=row();bad['mapping_p']=25.
        with self.assertRaisesRegex(ValueError,'mapping'):p.observe(bad)
        p.observe(row())
        with self.assertRaisesRegex(ValueError,'replay'):p.observe(row())


if __name__=='__main__':unittest.main()
