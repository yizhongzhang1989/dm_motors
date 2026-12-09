import unittest
import numpy as np
from ac_loading_raw_review import qualify_tail


class TailTests(unittest.TestCase):
    def series(self):
        t=np.r_[np.arange(.002,2.003,.002),2.003]
        return np.vstack([t,np.zeros((4,len(t)))])

    def test_preceding_disabled_sample_covers_offset_grid(self):
        result=qualify_tail(self.series(),.003,2.003)
        self.assertEqual(result['begin_tick'],96)
        self.assertEqual(result['first_tick'],64)
        self.assertEqual(result['end_tick']-result['begin_tick'],64000)

    def test_missing_start_or_finish_is_rejected(self):
        for s in (self.series()[:,1:],self.series()[:,:-1]):
            with self.assertRaises(AssertionError):qualify_tail(s,.003,2.003)

    def test_active_preceding_sample_is_rejected(self):
        s=self.series();s[4,0]=1
        with self.assertRaises(AssertionError):qualify_tail(s,.003,2.003)

    def test_interior_sample_gap_is_rejected(self):
        s=np.delete(self.series(),100,axis=1)
        with self.assertRaises(AssertionError):qualify_tail(s,.003,2.003)


if __name__=='__main__':unittest.main()
