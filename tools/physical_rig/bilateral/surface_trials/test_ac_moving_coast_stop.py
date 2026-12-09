import copy
import unittest

from ac_moving_coast_stop import MovingGuard, SPEC, validate_config
from ac_moving_coast_policy import MS, FIRST_ELAPSED
from test_ac_moving_coast_matches import IDENTITIES, pair
from test_ac_planned_coast_stop import healthy


def prepared(moving=True):
    p, _ = healthy(); g = MovingGuard(p.c26.plan_started, IDENTITIES)
    end = round(p.c26.plan_started*1e9)+FIRST_ELAPSED; now = end*1e-9
    for i in range(51):
        stamp = end-100*MS+i*2*MS
        for axis, sign in ((1,1),(3,-1)):
            f, row = pair(axis, stamp, 10+i, 48000+sign*(i//10 if moving else 0))
            g.raw(f, stamp*1e-9); g.feedback(axis, row, stamp*1e-9)
    for a in (1,3): p.c26.native_latest[a]['rx_steady']=end-8*MS
    return p, g, now


class MovingStopTests(unittest.TestCase):
    def test_decision_full_snapshot_and_deadline(self):
        p, g, now = prepared(); g.poll(now, True)
        r = g.trigger(p, now, lambda: now+.001)
        self.assertEqual(r['motion']['decision']['kind'], 1)
        self.assertEqual(r['motion']['decision']['evidence']['directed_bins'], ((1,5),(1,5)))
        self.assertEqual(r['matched_counts'], {1:51,3:51})
        self.assertAlmostEqual(r['latest_issue'], now+.004)
        self.assertFalse(r['normal_completion']); self.assertFalse(r['hardware_qualification'])

    def test_no_motion_cannot_be_triggered_before_fallback(self):
        p, g, now = prepared(False); self.assertIsNone(g.poll(now, True))
        with self.assertRaises(ValueError): g.trigger(p, now, lambda: now)

    def test_original_current_guards_still_reject(self):
        for modify in (
            lambda p: setattr(p,'failure','fault'),
            lambda p: setattr(p,'emergency',31.),
            lambda p: setattr(p,'finished',31.),
            lambda p: setattr(p,'armed',None),
            lambda p: p.first_fd.update({1:31.}),
            lambda p: setattr(p.c26,'failure','fault'),
            lambda p: setattr(p.off,'failure','fault'),
            lambda p: setattr(p.a,'fd_fence',31.),
            lambda p: setattr(p.c26,'fd_fence',31.),
            lambda p: setattr(p.a,'start',10.005),
            lambda p: setattr(p,'fresh_all',lambda now:False),
            lambda p: p.states[1].update(active_source='other'),
            lambda p: p.states[3].update(target_active=False),
            lambda p: p.states[2].update(target_active=True),
            lambda p: p.peaks[1].update(speed=.50001),
            lambda p: p.peaks[3].update(native=.80001),
            lambda p: p.c26.native_latest[1].update(rx_steady=0),
        ):
            p, g, now = prepared(); g.poll(now, True); modify(p)
            with self.subTest(modify=modify), self.assertRaises(ValueError):
                g.trigger(p, now, lambda: now)

    def test_snapshot_duration_does_not_extend_deadline(self):
        for lag in (.004001, -.001, float('nan'), True):
            p, g, now = prepared(); g.poll(now, True)
            with self.subTest(lag=lag), self.assertRaises(ValueError):
                g.trigger(p, now, lambda: lag if type(lag) is bool else now+lag)

    def test_start_rebinding_rejected(self):
        p, g, now = prepared(); g.poll(now, True); p.c26.plan_started += .002
        with self.assertRaisesRegex(ValueError,'start changed'): g.trigger(p, now, lambda:now)

    def test_snapshot_independent_of_future_updates(self):
        p, g, now = prepared(); g.poll(now, True); r = g.trigger(p, now, lambda:now)
        original = copy.deepcopy(r); p.peaks[1]['speed']=100.; g.matches.matched[1]=10000
        self.assertEqual(r,original)

    def test_only_exact_profile_config(self):
        self.assertEqual(validate_config({'planned_coast_stop':dict(SPEC)}),SPEC)
        self.assertIsNone(validate_config({},private=True))
        for spec in (None, {}, dict(SPEC,poll_phase=.001), dict(SPEC,elapsed=26.),
                     dict(SPEC,issuance_window=.005), dict(SPEC,joint_off_tail=2)):
            with self.subTest(spec=spec), self.assertRaises(ValueError):
                validate_config({'planned_coast_stop':spec})


if __name__ == '__main__':
    unittest.main()
