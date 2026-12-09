import math
import unittest

from callback_quiet_window import CallbackQuietWindow


class QuietWindowTests(unittest.TestCase):
    def setUp(self):
        self.gate = CallbackQuietWindow()
        self.count = 0
        self.now = 100.

    def cycle(self, velocity=0., state_velocity=None, enabled=False, step=.0021):
        self.count += 1
        self.now += step
        for axis in (1, 2):
            self.gate.feedback(axis, self.count, self.now, velocity, enabled, self.now)
            self.gate.state(axis, 0, 0, enabled, self.now,
                            velocity if state_velocity is None else state_velocity, self.now)

    def establish(self):
        for _ in range(6):
            self.cycle()
        self.assertTrue(self.gate.ready(self.now))

    def test_every_callback_counts_even_when_predicate_is_not_polled(self):
        for _ in range(4):
            self.cycle()
        self.assertFalse(self.gate.ready(self.now))
        self.cycle()
        self.assertTrue(self.gate.ready(self.now))
        for _ in range(8):
            self.cycle()
        self.assertTrue(self.gate.ready(self.now))
        self.assertEqual(self.gate.samples, {1: 13, 2: 13})

    def test_five_callbacks_cannot_replace_eight_ms_observation_or_source_span(self):
        for _ in range(7):
            self.cycle(step=.0005)
        self.assertFalse(self.gate.ready(self.now+.005))
        # A buffered burst with eight ms source coverage still needs eight ms
        # observed quiet, followed by continuing fresh feedback.
        gate = CallbackQuietWindow()
        for i in range(6):
            for axis in (1, 2):
                gate.feedback(axis, i+1, 100.+i*.0018, 0., False, 100.009)
                gate.state(axis, 0, 0, False, 100.+i*.0018, 0., 100.009)
        self.assertFalse(gate.ready(100.009))

    def test_intermediate_feedback_and_state_motion_are_not_hidden_by_polling(self):
        for state_fault in (False, True):
            with self.subTest(state_fault=state_fault):
                self.setUp();self.establish()
                self.cycle(velocity=0. if state_fault else .041,
                           state_velocity=.041 if state_fault else 0.)
                self.cycle()
                self.assertFalse(self.gate.ready(self.now))
                for _ in range(5):self.cycle()
                self.assertTrue(self.gate.ready(self.now))

    def test_enable_and_staleness_reset_complete_quiet_window(self):
        self.establish();self.cycle(enabled=True);self.cycle()
        self.assertFalse(self.gate.ready(self.now))
        self.establish();self.assertFalse(self.gate.ready(self.now+.011))
        self.now += .011;self.cycle()
        self.assertFalse(self.gate.ready(self.now))

    def test_missing_replayed_backward_counts_or_clock_do_not_inherit_quiet(self):
        for kind in ('gap','replay','backwards_count','backwards_source'):
            with self.subTest(kind=kind):
                self.setUp();self.establish();self.now += .001
                count={'gap':self.count+2,'replay':self.count,'backwards_count':self.count-1,'backwards_source':self.count+1}[kind]
                acquired=self.now-.003 if kind=='backwards_source' else self.now
                self.gate.feedback(1,count,acquired,0.,False,self.now)
                self.assertFalse(self.gate.ready(self.now))

    def test_one_axis_stopped_and_stale_state_do_not_pass(self):
        self.establish();self.now += .011;self.count += 1
        self.gate.feedback(1,self.count,self.now,0.,False,self.now)
        self.gate.state(1,0,0,False,self.now,0.,self.now)
        self.assertFalse(self.gate.ready(self.now))
        self.gate.feedback(2,self.count,self.now,0.,False,self.now)
        self.assertFalse(self.gate.ready(self.now))

    def test_nonfinite_future_and_wrong_types_fail_closed(self):
        for key,value in [('velocity',math.nan),('velocity',math.inf),('acquired',math.nan),
                          ('acquired',101.),('count',True),('count',1.5),('target_active',0)]:
            with self.subTest(key=key,value=value):
                self.setUp();self.establish();row=dict(axis=1,count=self.count+1,acquired=self.now,velocity=0.,target_active=False,now=self.now);row[key]=value
                self.gate.feedback(**row);self.assertFalse(self.gate.ready(self.now))
        self.setUp();self.establish();self.assertFalse(self.gate.ready(self.now-.001))
        self.assertFalse(self.gate.ready(math.nan))
        for axis in (0,3,True,1.0):
            with self.assertRaises(ValueError):self.gate.feedback(axis,1,100.,0.,False,100.)


if __name__ == '__main__':
    unittest.main()
