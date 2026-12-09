import unittest
from witness_ready_window import WitnessReadyWindow


class Tests(unittest.TestCase):
    def test_ready_only_after_continuous_quarter_second(self):
        w=WitnessReadyWindow(0)
        for i in range(250):
            now=i*1_000_000
            self.assertFalse(w.observe(now,30+i,now,now))
        self.assertTrue(w.observe(250_000_000,280,250_000_000,250_000_000))
        self.assertEqual(w.ready_ns,250_000_000)

    def test_momentarily_fresh_backlog_is_not_ready(self):
        w=WitnessReadyWindow(0)
        self.assertFalse(w.observe(100_000_000,69,80_242_561,100_000_000))
        self.assertFalse(w.observe(100_300_000,69,80_242_561,100_000_000))
        self.assertIsNone(w.stable_since_ns)
        self.assertEqual(w.resets,1)

    def test_poll_gap_resets_even_with_fresh_latest_packet(self):
        w=WitnessReadyWindow(0)
        for i in range(20):w.observe(i*10_000_000,30+i,i*10_000_000,i*10_000_000)
        self.assertFalse(w.observe(250_000_000,60,250_000_000,250_000_000))
        self.assertEqual(w.stable_since_ns,250_000_000)
        self.assertEqual(w.resets,1)

    def test_count_and_status_are_required(self):
        for count,stamp in [(29,0),(30,None)]:
            w=WitnessReadyWindow(0)
            self.assertFalse(w.observe(0,count,0,stamp))
            self.assertIsNone(w.stable_since_ns)
        w=WitnessReadyWindow(0)
        self.assertFalse(w.observe(2_000_000_000,30,2_000_000_000,0))

    def test_stale_constant_completion_cannot_accumulate_time(self):
        w=WitnessReadyWindow(0)
        for i in range(300):self.assertFalse(w.observe(i*1_000_000,30,0,i*1_000_000))
        self.assertIsNone(w.ready_ns)

    def test_deadline_is_never_extended(self):
        w=WitnessReadyWindow(0)
        for i in range(7800,8000):w.observe(i*1_000_000,30+i,i*1_000_000,i*1_000_000)
        with self.assertRaises(TimeoutError):w.observe(8_000_000_000,9000,8_000_000_000,8_000_000_000)

    def test_bad_clock_and_count_rejected(self):
        w=WitnessReadyWindow(0);w.observe(10,30,10,10)
        for args in [(9,30,9,9),(11,29,11,11),(11,31,12,11),(11,31,11,12),(11,True,11,11)]:
            with self.assertRaises(ValueError):w.observe(*args)
        with self.assertRaises(ValueError):WitnessReadyWindow(True)


if __name__=='__main__':unittest.main()
