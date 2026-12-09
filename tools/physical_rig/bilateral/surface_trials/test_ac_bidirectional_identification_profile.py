import math
import unittest

from ac_balanced_frequency_profile import encode, raw_hex
import ac_bidirectional_identification_profile as p


class ProfileTest(unittest.TestCase):
    def test_entire_grid_exact_wire_and_signed_input(self):
        anchor=p.anchor_from_native(5.451211929321289)
        deltas=[]
        for i in range(p.END+1):
            for axis in (1,3):
                codes=p.codes_at(axis,i,anchor)
                self.assertEqual(encode(p.target_at(axis,i,anchor)),codes)
                self.assertEqual(len(bytes.fromhex(raw_hex(codes))),8)
            deltas.append(p.codes_at(3,i,anchor)[4]-p.C_BASE_FF)
        self.assertEqual(sum(deltas),0)
        self.assertEqual((min(deltas),max(deltas)),(-61,61))
        self.assertTrue(all(x==0 for x in deltas[:11501]))
        self.assertTrue(all(x==0 for x in deltas[12700:]))
        self.assertEqual(deltas[11500:11951],[-x for x in deltas[12250:12701]])
        self.assertLessEqual(max(abs(b-a)for a,b in zip(deltas,deltas[1:])),1)

    def test_decoded_baseline_and_bounded_local_native_budget(self):
        # Both zero-speed biases cancel on decoded codes, not requested floats.
        v=2047*100/4095-50
        for d,f in [(p.A_D,p.A_FF),(p.C_D,p.C_BASE_FF)]:
            self.assertAlmostEqual(d*5/4095*v+f*20/4095-10,0.,places=12)
        peak=0.
        for error in (-.02,0.,.02):
            for velocity in (-.1,0.,.1):
                A=p.A_P*500/4095*error+p.A_D*5/4095*(v-velocity)+p.A_FF*20/4095-10
                for delta in (-61,0,61):
                    C=p.C_D*5/4095*(v-velocity)+(p.C_BASE_FF+delta)*20/4095-10
                    peak=max(peak,abs(A),abs(C))
        self.assertLess(peak,.6)
        # This is explicitly a local command budget; no whole-plant safety claim.
        self.assertFalse(p.metadata(p.anchor_from_native(5.451))['hardware_admission'])

    def test_native_anchor_domain_and_invalid_requests(self):
        for angle in (-12.29,0.,5.451211929321289,12.29):
            anchor=p.anchor_from_native(angle)
            actual=anchor*p.POSITION_BIN-12.5
            self.assertGreaterEqual(angle-actual,-1e-14)
            self.assertLess(angle-actual,p.POSITION_BIN+1e-14)
            self.assertEqual(encode(p.target_at(1,0,anchor))[0],anchor)
        for value in (float('nan'),float('inf'),-334.3,-12.5,12.5,True):
            with self.assertRaises(ValueError):p.anchor_from_native(value)
        for args in ((2,0,47000),(True,0,47000),(1,-1,47000),(3,13001,47000),
                     (3,.5,47000),(1,0,True),(1,0,524),(1,0,65010)):
            with self.assertRaises(ValueError):p.codes_at(*args)


if __name__=='__main__':unittest.main()
