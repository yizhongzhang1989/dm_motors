import copy
import unittest

import test_contact_release_persistence as inherited
from contact_release_four_bins import PersistentUnloadTrigger,derive_witness
from contact_release_persistence import PersistentUnloadTrigger as TwoBinTrigger
from contact_release_trigger import POSITION_BIN,Observation
import contact_release_witness as base

Witness,Binding=derive_witness(base)
# Re-run the existing 11 coverage/gap/arrival/deadline tests with this detector.
inherited.PersistentUnloadTrigger=PersistentUnloadTrigger
inherited.Witness,inherited.Binding=Witness,Binding
PersistentTests=inherited.PersistentTests


def capped_stream(cap,face='lower'):
    sign=1 if face=='lower' else -1
    boundary=-334.6786850441074 if face=='lower' else -328.99126610741183
    yield Observation(2,99,7.8,7.8,boundary,True,True)
    for i in range(160):
        t=8.+i*.002;steps=min(cap,i//16)
        for axis in (1,2,3):
            direction=sign if axis!=3 else -sign
            origin=boundary+sign*3*POSITION_BIN if axis==2 else 5.
            yield Observation(axis,100+i,t,t+.0002,origin+direction*steps*POSITION_BIN,True,True)


class FourBinTests(unittest.TestCase):
    def test_three_bins_that_old_detector_accepts_are_rejected(self):
        for face in ('lower','upper'):
            old=TwoBinTrigger(0.,face);new=PersistentUnloadTrigger(0.,face);seen=None
            for p in capped_stream(3,face):
                seen=seen or old.observe(p)
                self.assertIsNone(new.observe(p))
            self.assertIsNotNone(seen)

    def test_four_bins_latch_after_earlier_rejections(self):
        for face in ('lower','upper'):
            d=PersistentUnloadTrigger(0.,face);event=None
            for p in capped_stream(4,face):
                value=d.observe(p)
                if value:
                    event=event or copy.deepcopy(value);self.assertEqual(event,value)
            self.assertIsNotNone(event)
            self.assertGreaterEqual(event['host_time'],8.128)

    def test_independent_witness_rejects_weaker_parent_event(self):
        d=TwoBinTrigger(0.,'lower');w=Witness(0.,'lower');event=None
        for p in capped_stream(3):
            w.observe(p);event=d.observe(p)
            if event:break
        self.assertIsNotNone(event)
        with self.assertRaisesRegex(ValueError,'four inward'):w.verify(event,event['host_time'])


if __name__=='__main__':unittest.main()
