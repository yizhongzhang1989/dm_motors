"""Preparation startup chronology and early stop; no motion or measurement credit."""
import copy
import unittest
from feedback_pose_observation import WINDOWS, next_session_duration, verify_initial_coverage


class PoseObservationTests(unittest.TestCase):
    def window(self):
        return dict(requested=100.,duration=.3,session_duration=.35,reply=100.005,last={'rx_steady':100010000000})

    def test_start_lead_and_read_reserve_keep_original_limits(self):
        for lead in (0., .15):
            r=verify_initial_coverage([self.window()],100.+lead)
            self.assertLessEqual(r['required_startup_end'],r['observation_end']+1e-12)
            self.assertEqual(r['read_reserve'],.05)
            self.assertFalse(r['measurement_credit'])
        for lead in (-.001,.150001):
            with self.assertRaises(ValueError):verify_initial_coverage([self.window()],100.+lead)

    def test_missing_reply_sample_and_wrong_duration_fail(self):
        for key,value in [('reply',None),('last',None),('duration',2.05),('session_duration',.3)]:
            w=self.window();w[key]=value
            with self.assertRaises(ValueError):verify_initial_coverage([w],100.1)
        with self.assertRaises(ValueError):verify_initial_coverage([],100.1)

    def test_one_read_session_ends_before_earliest_arrival_withdrawal(self):
        self.assertEqual(next_session_duration([]),.35)
        self.assertLess(.35,.5+1.)
        with self.assertRaises(ValueError):next_session_duration([self.window()])
        self.assertEqual(WINDOWS,((0.,.3),))


if __name__=='__main__':unittest.main()
