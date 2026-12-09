import unittest
from post_stop_native import closure_matched
class ClosureTests(unittest.TestCase):
    def state(self):return {a:(11_000_000,dict(feedback_receive_time=.010)) for a in (1,2,3)}
    def history(self):return {a:[(10_000_000,11_000_000)] for a in (1,2,3)}
    def test_complete_match(self):self.assertTrue(closure_matched(self.state(),self.history()))
    def test_last_state_waits_for_its_raw_acquisition(self):
        s,h=self.state(),self.history();s[1][1]['feedback_receive_time']=.012
        self.assertFalse(closure_matched(s,h));h[1].append((12_000_000,13_000_000))
        self.assertTrue(closure_matched(s,h))
    def test_latest_state_cannot_match_an_older_raw(self):
        s,h=self.state(),self.history();h[2]=[(9_000_000,10_000_000)]
        self.assertFalse(closure_matched(s,h))
    def test_nanosecond_conversion_tolerance_is_bounded(self):
        s,h=self.state(),self.history();h[3]=[(10_000_003,11_000_000)]
        self.assertTrue(closure_matched(s,h));h[3]=[(10_000_004,11_000_000)]
        self.assertFalse(closure_matched(s,h))
if __name__=='__main__':unittest.main(verbosity=2)
