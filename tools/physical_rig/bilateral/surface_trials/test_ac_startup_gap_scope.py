import unittest
from ac_startup_gap_scope import startup_gaps


class StartupGapScopeTests(unittest.TestCase):
    def test_retains_pre_enable_missing_count(self):
        rows=[dict(receive_time=t,feedback_count=c,target_active=False)for t,c in((1.,1),(1.004,3),(2.002,4))]
        self.assertEqual(startup_gaps(rows,2.)[0]['missing'],1)

    def test_active_boundary_replay_or_active_flag_rejected(self):
        for t,c,active in((2.,3,False),(2.001,3,False),(1.004,1,False),(1.004,3,True)):
            rows=[dict(receive_time=1.,feedback_count=1,target_active=False),dict(receive_time=t,feedback_count=c,target_active=active)]
            with self.assertRaises(ValueError):startup_gaps(rows,2.)


if __name__=='__main__':unittest.main()
