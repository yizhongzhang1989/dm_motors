import copy
import unittest

import local_contact_hold as H
from bilateral_local_contact_disabled_recovery import pose_from_native


class LocalContactTest(unittest.TestCase):
    def snapshot(self):
        return {p:{'state':dict(position=q,native_position=n,absolute_position_valid=True)}
                for p,q,n in [('8081',2.556952476501465,2.556839856565194),
                              ('8082',-334.6809997558594,-9.67593652246891),
                              ('8088',11.627102851867676,11.626802471961547)]}

    def raw(self,axis,delta=0.,status=0):
        port={1:'8081',2:'8082',3:'8088'}[axis]
        native=self.snapshot()[port]['state']['native_position']+delta
        q=round((native+12.5)/H.POSITION_BIN);v=t=2047
        d=bytes([axis+16*status,q>>8,q&255,v>>4,((v&15)<<4)+(t>>8),t&255,25,25])
        return dict(kind='RX',id=0,length=8,channel=0,fd=False,brs=False,
                    extended=False,rtr=False,error=False,data=d.hex(),ns=100000000000)

    def test_full_reversal_plan_with_repeated_first_plateau(self):
        values=[H.target_at(i,63246) for i in range(13001)]
        codes=[int((v['position']+12.5)/H.POSITION_BIN) for v in values]
        self.assertEqual(len(set(codes[2500:4501])),1)
        self.assertEqual(len(set(codes[6500:9001])),1)
        self.assertEqual(len(set(codes[10500:])),1)
        self.assertEqual(codes[2500],codes[-1])
        self.assertGreater(codes[6500],codes[-1])
        self.assertEqual(max(codes)-min(codes),round(.05/H.POSITION_BIN))
        self.assertLessEqual(max(abs(b-a) for a,b in zip(codes,codes[1:])),1)
        self.assertTrue(all(v['kp']==82.5*500/4095 and v['kd']==164.5*5/4095 and v['torque']==v['velocity']==0. for v in values))

    def test_local_entry_rejects_approach_origin(self):
        q={a:self.snapshot()[p]['state']['position'] for a,p in ((1,'8081'),(2,'8082'),(3,'8088'))}
        H.entry(q)
        q[2]=H.LOWER+.263
        with self.assertRaises(ValueError):H.entry(q)

    def test_prospective_end_poses_pass_active_and_disabled_phase(self):
        for a,p in ((1,'8081'),(2,'8082'),(3,'8088')):
            origin=self.snapshot()[p]['state']['position']
            for delta in (-.04,0.,.04):
                H.check_position(a,origin+delta,origin)
                result=pose_from_native(self.snapshot(),self.raw(a,delta),100001000000,99999000000)
                self.assertLess(abs(result['native_delta']-delta),H.POSITION_BIN)

    def test_outside_bounds_rejected_by_both_phases(self):
        for a,p in ((1,'8081'),(2,'8082'),(3,'8088')):
            origin=self.snapshot()[p]['state']['position']
            for delta in (-.051,.051):
                with self.assertRaises(ValueError):H.check_position(a,origin+delta,origin)
                with self.assertRaises(ValueError):pose_from_native(self.snapshot(),self.raw(a,delta),100001000000,99999000000)

    def test_disabled_requires_status_freshness_fence_and_original_anchor(self):
        for a in (1,2,3):
            with self.assertRaises(ValueError):pose_from_native(self.snapshot(),self.raw(a,status=1),100001000000,99999000000)
            with self.assertRaises(ValueError):pose_from_native(self.snapshot(),self.raw(a),100020000000,99999000000)
            with self.assertRaises(ValueError):pose_from_native(self.snapshot(),self.raw(a),100001000000,100000000000)
        bad=copy.deepcopy(self.snapshot());bad['8082']['state']['position']+=.3
        with self.assertRaises(ValueError):pose_from_native(bad,self.raw(2),100001000000,99999000000)

    def test_raw_frame_metadata_and_native_range(self):
        for flag in ('fd','brs','extended','rtr','error'):
            row=self.raw(2);row[flag]=True
            with self.assertRaises(ValueError):pose_from_native(self.snapshot(),row,100001000000,99999000000)
        with self.assertRaises(ValueError):H.target_at(13000,65534)
        with self.assertRaises(ValueError):H.target_at(True,63246)


if __name__=='__main__':unittest.main()
