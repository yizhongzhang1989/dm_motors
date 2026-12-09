import unittest

from contact_motion_persistence import classify, window, POSITION_BIN


def packets(direction=1, chatter=False):
    return [dict(receive_time=1.+i*.002, host_time=1.+i*.002+.001,
                 position=direction*POSITION_BIN*(i % 2 if chatter else i//2),
                 feedback_count=i+1, absolute_position_valid=True, target_active=True)
            for i in range(110)]


class PersistenceTest(unittest.TestCase):
    def test_sustained_inward_and_mirrored_face(self):
        for face, sign in [('lower', 1), ('upper', -1)]:
            d=classify({1:packets(sign), 2:packets(sign), 3:packets(-sign)}, 1.21, face)
            self.assertTrue(all(v['passed'] for v in d['candidates']))

    def test_one_code_chatter_has_no_multicode_progress(self):
        d=classify({a:packets(-1 if a==3 else 1, True) for a in (1,2,3)}, 1.21, 'lower')
        self.assertFalse(any(v['passed'] for v in d['candidates']))
        self.assertGreater(d['windows']['0.1']['2']['reverse_path_bins'], 10)

    def test_outward_motion_is_not_absolute_motion(self):
        d=classify({a:packets(-1) for a in (1,2,3)}, 1.21, 'lower')
        self.assertFalse(any(v['passed'] for v in d['candidates']))

    def test_strictly_pre_stamp_and_acquisition_vs_arrival(self):
        p=packets();p[-6]['host_time']=1.212
        acquired=window(p,1.21,.020,1)
        causal=window(p,1.21,.020,1,causal=True)
        self.assertEqual(acquired['last_sequence'],105)
        self.assertEqual(causal['last_sequence'],104)
        self.assertLess(acquired['last_receive_time'],1.21)

    def test_reject_gap_and_stale_endpoints(self):
        p=packets()
        for bad in [p[:100]+p[101:], p[:100], p[20:]]:
            with self.assertRaises(ValueError): window(bad,1.21,.200,1)

    def test_validity_and_inactive_metadata_are_distinct(self):
        p=packets();p[103]['target_active']=False
        self.assertFalse(window(p,1.21,.020,1)['all_target_active'])
        p[103]['absolute_position_valid']=False
        with self.assertRaises(ValueError): window(p,1.21,.020,1)


if __name__ == '__main__':
    unittest.main()
