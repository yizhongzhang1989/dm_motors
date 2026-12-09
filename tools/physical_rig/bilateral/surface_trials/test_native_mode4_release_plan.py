import math,struct,unittest
import native_mode4_release_plan as p


class ReleasePlanTest(unittest.TestCase):
    def test_all_nonzero_codes_survive_wire_encoding_and_end_means_no_target(self):
        codes=[p.sample(i/1000)for i in range(350)]
        self.assertEqual(codes[0],600);self.assertEqual(codes[-1],1)
        self.assertTrue(all(a>=b>=1 for a,b in zip(codes,codes[1:])))
        self.assertTrue(all(math.floor(p.current_ratio(v)*10000)==v for v in codes))
        self.assertEqual(p.current_ratio(codes[0]),.06)
        self.assertTrue(all(0<p.current_ratio(v)<=.06 for v in codes))
        self.assertTrue(all(p.sample(i/1000)==1 for i in range(300,350)))
        self.assertIsNone(p.sample(.35));self.assertIsNone(p.sample(1.))
        for v in[-1,math.inf,math.nan]:
            with self.assertRaises(ValueError):p.sample(v)

    def test_actual_frame_checker_rejects_resumed_effort_zero_wrong_position_or_velocity(self):
        q=11.2342
        frame=lambda i,pos=q,v=2:struct.pack('<fHH',pos,v,i)
        p.verify_targets([frame(600),frame(200),frame(1)],q)
        for seq in[[frame(600),frame(200),frame(250)],[frame(600),frame(0)],
                    [frame(600),frame(1,pos=q+.001)],[frame(600),frame(1,v=0)],
                    [frame(600),frame(200)],[frame(300),frame(1)],[]]:
            with self.subTest(seq=seq),self.assertRaises(ValueError):p.verify_targets(seq,q)


if __name__=='__main__':unittest.main(verbosity=2)
