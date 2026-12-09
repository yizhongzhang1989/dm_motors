import copy
import unittest
from types import SimpleNamespace as NS
from ac_planned_coast_stop import SPEC, validate_config, trigger


def healthy():
    t = 10.+SPEC['elapsed']
    states = {a: dict(phase=2 if a != 2 else 0, status=int(a != 2),
                     target_active=a != 2, output_inhibited=False,
                     active_source={1: 'a', 2: '', 3: 'c'}[a]) for a in (1, 2, 3)}
    native = {a: dict(source_id='a' if a == 1 else 'c', observation_id=100,
                      rx_steady=round((t-.008)*1e9), native_position=6.) for a in (1, 3)}
    p = NS(a=NS(start=10., fd_fence=None),
           c26=NS(plan_started=10., failure=None, fd_fence=None, native_latest=native),
           off=NS(failure=None), armed=9., failure=None, emergency=None,
           finished=None, first_fd={}, fresh_all=lambda now: True,
           freshness_snapshot=lambda now: {'bus_age': .001}, states=states,
           sources={1: 'a', 3: 'c'}, checked={a: 100 for a in (1, 2, 3)},
           native_checked={a: 90 for a in (1, 2, 3)},
           peaks={a: dict(speed=.1, travel=.05, torque=.2, native=.3) for a in (1, 2, 3)},
           samples={a: dict(receive_time=t-.002, feedback_count=200,
                           position=6., velocity=.02, torque=.1) for a in (1, 2, 3)})
    return p, t


class PlannedStopTests(unittest.TestCase):
    def test_hardware_cannot_fall_back_to_normal(self):
        for value in (None, {}, dict(SPEC, elapsed=26.), dict(SPEC, issuance_window=.005),
                      dict(SPEC, joint_off_tail=2), dict(SPEC, extra=True)):
            with self.subTest(value=value), self.assertRaises(ValueError):
                validate_config({'planned_coast_stop': value})
        self.assertIsNone(validate_config({}, private=True))
        self.assertEqual(validate_config({'planned_coast_stop': dict(SPEC)}), SPEC)

    def test_exact_cut_and_boundaries(self):
        for dt in (0., .004):
            p, t = healthy()
            r = trigger(p, t+dt, lambda: t+dt)
            self.assertEqual(r['triggered_at'], t+dt)
            self.assertFalse(r['normal_completion'])
            self.assertFalse(r['hardware_qualification'])
        for dt in (-.000001, .004001):
            p, t = healthy()
            with self.subTest(dt=dt), self.assertRaises(ValueError):
                trigger(p, t+dt, lambda: t+dt)

    def test_snapshot_cost_cannot_extend_deadline(self):
        p, t = healthy()
        for returned in (t-.0001, t+.004001, float('nan'), True):
            with self.subTest(returned=returned), self.assertRaises(ValueError):
                trigger(p, t, lambda: returned)

    def test_prior_failures_or_stops_reject(self):
        for name, value in [('failure', 'unrelated'), ('emergency', 30.), ('finished', 30.),
                            ('armed', None), ('first_fd', {3: 30.})]:
            p, t = healthy(); setattr(p, name, value)
            with self.subTest(name=name), self.assertRaises(ValueError):
                trigger(p, t, lambda: t)
        for part, name, value in [('c26', 'failure', 'stale'), ('off', 'failure', 'gap'),
                                  ('a', 'fd_fence', 30.), ('c26', 'fd_fence', 30.),
                                  ('a', 'start', 10.00401), ('a', 'start', None)]:
            p, t = healthy(); setattr(getattr(p, part), name, value)
            with self.subTest(part=part, name=name), self.assertRaises(ValueError):
                trigger(p, t, lambda: t)

    def test_freshness_and_source_loss_reject(self):
        p, t = healthy(); p.fresh_all=lambda now: False
        with self.assertRaises(ValueError): trigger(p, t, lambda: t)
        for axis in (1, 3):
            for age in (.020001, -.001):
                p, t = healthy(); p.c26.native_latest[axis]['rx_steady']=round((t-age)*1e9)
                with self.subTest(axis=axis, age=age), self.assertRaises(ValueError):
                    trigger(p, t, lambda: t)
            p, t = healthy(); p.states[axis]['active_source']='other'
            with self.assertRaises(ValueError): trigger(p, t, lambda: t)
        p, t = healthy(); p.states[2]['target_active']=True
        with self.assertRaises(ValueError): trigger(p, t, lambda: t)

    def test_record_independent_of_later_updates(self):
        p, t = healthy(); r=trigger(p, t, lambda: t); before=copy.deepcopy(r)
        p.peaks[1]['speed']=100.; p.samples[3]['position']=100.
        p.c26.native_latest[3]['native_position']=100.
        self.assertEqual(r, before)

    def test_physical_peak_exceedances_reject(self):
        for key, value in [('speed', .50001), ('travel', .20001), ('torque', .80001),
                            ('native', .80001), ('speed', float('nan'))]:
            p, t = healthy(); p.peaks[1][key]=value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                trigger(p, t, lambda: t)


if __name__ == '__main__':
    unittest.main()
