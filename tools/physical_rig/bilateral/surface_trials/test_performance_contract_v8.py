import math
import unittest

import numpy as np

from following_trajectory_v10 import evaluate, POSITION_BIN
from saved_following_v10 import assess as saved_assess
from usability_release_v7 import assess as release
from usability_release_v6 import assess as legacy_release


class FollowingContract(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(1251) / 500
        self.a = .04 * self.t

    def score(self, b=None, a=None, t=None, **kw):
        t = self.t if t is None else t
        a = self.a if a is None else a
        b = a if b is None else b
        args = dict(positions={'A': np.c_[t, a], 'B': np.c_[t, b]},
                    origins={'A': 0., 'B': 0.}, begin=0., end=2.5, direction=1,
                    requested_stroke_rad=.1, reference_verified=True,
                    protocol_verified=True, lifecycle_verified=True, free_verified=True)
        args.update(kw)
        return evaluate(**args)

    def test_exact_copy_and_pauses(self):
        self.assertEqual(self.score()['status'], 'passed')
        a = .04 * np.minimum(self.t*2, 2.5)
        self.assertEqual(self.score(a=a)['status'], 'passed')
        self.assertEqual(self.score(a=np.zeros_like(a))['status'], 'not_covered')

    def test_stuck_reverse_response_loss_offset_and_large_delay(self):
        for b in (np.zeros_like(self.a), -self.a, .04*np.minimum(self.t, 1.25),
                  self.a-.02, .04*np.maximum(0, self.t-.4)):
            self.assertEqual(self.score(b)['status'], 'failed')

    def test_peak_boundary_both_directions(self):
        pulse = np.maximum(0, 1-abs(self.t-1)/.01)
        for sign in (-1, 1):
            for size, good in ((.009999, True), (.01, True), (.010001, False)):
                result = self.score(sign*(self.a-size*pulse), sign*self.a, direction=sign)
                self.assertEqual(result['checks']['maximum_absolute_error'], good)
                self.assertAlmostEqual(result['metrics']['maximum_absolute_error'], size)

    def test_exact_RMS_triangle_boundary_and_density_invariance(self):
        # A triangular error has integral h²*T/3 independently of its grid density.
        for size, good in ((.004999, True), (.005, True), (.005001, False)):
            h = math.sqrt(3)*size
            previous = None
            for t in (self.t, np.unique(np.r_[self.t, np.arange(.001, 1.25, .001)])):
                err = h*(1-abs(t-1.25)/1.25)
                r = self.score(.04*t-err, .04*t, t=t)
                self.assertAlmostEqual(r['squared_error_integral_rad2_s'], h*h*2.5/3, places=14)
                self.assertAlmostEqual(r['metrics']['time_weighted_RMS_error'], size, places=13)
                self.assertEqual(r['checks']['time_weighted_RMS_error'], good)
                if previous is not None:
                    self.assertAlmostEqual(r['metrics']['time_weighted_RMS_error'], previous, places=14)
                previous = r['metrics']['time_weighted_RMS_error']

    def test_final_error_boundary(self):
        for sign in (-1, 1):
            for size, good in ((.004999, True), (.005, True), (.005001, False)):
                r = self.score(sign*(self.a-size*self.t/2.5), sign*self.a, direction=sign)
                self.assertEqual(r['checks']['final_absolute_error'], good)
                self.assertEqual(r['status']=='passed', good)

    def test_backward_departure_boundary(self):
        for sign in (-1, 1):
            for amount, good in ((.001999, True), (.002, True), (.002001, False)):
                b = np.interp(self.t, [0, 1, 1.02, 1.04, 2.5], [0, .04, .04-amount, .0416, .1])
                r = self.score(sign*b, sign*self.a, direction=sign)
                self.assertAlmostEqual(r['metrics']['maximum_backward_departure_B'], amount)
                self.assertEqual(r['checks']['maximum_backward_departure_B'], good)

    def test_input_completion_and_net_ratio_boundaries(self):
        for fraction, good in ((.79999, False), (.8, True), (1.2, True), (1.20001, False)):
            self.assertEqual(self.score(a=self.a*fraction)['declared_motion_completed'], good)
        for ratio, good in ((.49999, False), (.5, True), (1.5, True), (1.50001, False)):
            self.assertEqual(self.score(self.a*ratio)['checks']['net_progress'], good)

    def test_resolution_floors_are_declared(self):
        r = self.score(a=self.a*.001, requested_stroke_rad=.0001)
        self.assertAlmostEqual(r['limits_rad']['maximum_absolute_error'], 4*POSITION_BIN)
        for k in ('time_weighted_RMS_error', 'final_absolute_error', 'maximum_backward_departure_B'):
            self.assertAlmostEqual(r['limits_rad'][k], 2*POSITION_BIN)

    def test_each_evidence_gate_and_wrong_origins(self):
        for key in ('reference_verified', 'free_verified', 'protocol_verified', 'lifecycle_verified'):
            self.assertEqual(self.score(**{key: False})['status'], 'not_covered')
            with self.assertRaises(ValueError):
                self.score(**{key: 1})
        self.assertEqual(self.score(origins={'A': .02, 'B': 0.})['status'], 'failed')

    def test_missing_stroke_and_malformed_inputs(self):
        self.assertEqual(self.score(requested_stroke_rad=None)['status'], 'not_covered')
        for x in (0., -1., True, float('nan'), float('inf')):
            with self.assertRaises(ValueError):self.score(requested_stroke_rad=x)
        for x in (True, 0, 2):
            with self.assertRaises(ValueError):self.score(direction=x)
        with self.assertRaises(ValueError):self.score(end=0.)
        with self.assertRaises(ValueError):self.score(origins={'A': 0.})

    def test_coverage_gap_and_duplicate_regressed_nonfinite_samples(self):
        for t in (self.t[1:], self.t[:-1], np.delete(self.t, np.arange(100, 120))):
            self.assertEqual(self.score(a=.04*t, t=t)['status'], 'not_covered')
        for t in (np.r_[self.t[:100], self.t[99:]], self.t[::-1]):
            with self.assertRaises(ValueError):self.score(a=.04*t, t=t)
        a = self.a.copy();a[50] = np.nan
        with self.assertRaises(ValueError):self.score(a=a)

    def test_all_union_knots_and_time_translation(self):
        t = np.unique(np.r_[self.t, 1.001])
        b = .04*t - .02*np.maximum(0, 1-abs(t-1.001)/.001)
        pos = {'A': np.c_[self.t, self.a], 'B': np.c_[t, b]}
        r = self.score(positions=pos)
        self.assertAlmostEqual(r['metrics']['maximum_absolute_error'], .02)
        self.assertFalse(r['checks']['maximum_absolute_error'])
        shifted = self.score(positions={k: v+[100., 0.] for k, v in pos.items()}, begin=100., end=102.5)
        self.assertEqual(r['status'], shifted['status'])
        for key, value in r['metrics'].items():self.assertAlmostEqual(value, shifted['metrics'][key], places=11)

    def test_piecewise_linear_resampling_phase(self):
        def q(t):return np.interp(t, [0, .6, 1.4, 2.5], [0, .04, .04, .1])
        scores=[]
        for phase in (0., .0007, .0013):
            t=np.unique(np.r_[0., .6, 1.4, 2.5, np.arange(phase, 2.5, .002)])
            r=self.score(a=q(t), t=t);scores.append(r)
        self.assertTrue(all(r['status']=='passed' for r in scores))
        self.assertTrue(all(r['metrics']['maximum_absolute_error']==0. for r in scores))

    def test_strict_twenty_ms_source_gap(self):
        for gap, covered in ((.019999, True), (.02, False), (.020001, False)):
            t=np.r_[0., gap, np.arange(.022,2.5,.002),2.5]
            self.assertEqual(self.score(a=.04*t,t=t)['raw_window_coverage'],covered)

    def test_saved_adapter_retains_legacy_and_requires_matching_origins(self):
        fb=[dict(axis=a,receive_time=float(t),position=float(q),feedback_count=i+1,absolute_position_valid=True)
            for a in (1,2) for i,(t,q) in enumerate(zip(self.t,self.a))]
        states=[dict(controller_source='synthetic_evidence',phase=3,direction=1,origin_a=0.,origin_b=0.,host_time=t) for t in (0.,2.5)]
        args=dict(lifecycle_origins=[0.,0.],protocol_verified=True,lifecycle_verified=True,
                  expected_source='synthetic_evidence',go=0.,begin=0.,end=2.5,direction=1,
                  free_verified=True,requested_stroke_rad=.1,requested_speed=.04)
        r=saved_assess(iter(fb),iter(states),**args)
        self.assertEqual(set(r['scores']),{'v7','v8','v9','v10'})
        self.assertEqual(r['score']['status'],'passed')
        states[0]['origin_a']=.01
        with self.assertRaises(ValueError):saved_assess(fb,states,**args)
        states[0]['origin_a']=0.
        for key in ('protocol_verified','lifecycle_verified'):
            with self.assertRaises(ValueError):saved_assess(fb,states,**dict(args,**{key:False}))


class ReleaseContract(unittest.TestCase):
    def setUp(self):
        self.t=np.arange(2501)/500
        self.evidence=dict(evidence_verified=True,input_removed=True,bilateral_active=True,
                           master_unclamped=True,release_kind='moving',motion_verified=True)

    def score(self,b=None,**kw):
        q={'A':np.zeros_like(self.t),'B':np.zeros_like(self.t) if b is None else b}
        return release(self.t,q,requested_stroke_rad=.1,**dict(self.evidence,**kw))

    def test_excursion_boundary_and_preserved_other_checks(self):
        pulse=np.maximum(0,1-abs(self.t-.02)/.02)
        for sign in (-1,1):
            for amount,good in ((.004999,True),(.005,True),(.005001,False)):
                r=self.score(sign*amount*pulse)
                self.assertEqual(r['status']=='passed',good)
                for axis,row in r['recovery'].items():
                    old=r['legacy_v6']['recovery'][axis]
                    self.assertEqual(row['metrics'],old['metrics'])
                    for key in row['checks']:
                        if key!='recovery_interval_excursion':self.assertEqual(row['checks'][key],old['checks'][key])
                self.assertEqual(r['legacy_v6']['status'],'failed')

    def test_sustained_growing_oscillation_late_settling_and_drift(self):
        bad=[.003*np.sin(2*np.pi*5*self.t), .001*self.t*np.sin(2*np.pi*5*self.t),
             .003*(self.t<.6), .002*np.clip((self.t-4.5)/.5,0,1)]
        for b in bad:self.assertEqual(self.score(b)['status'],'failed')

    def test_every_evidence_gate_remains_required(self):
        for key in ('evidence_verified','input_removed','bilateral_active','master_unclamped','motion_verified'):
            self.assertEqual(self.score(**{key:False})['status'],'ineligible')

    def test_missing_stroke_and_held_release_never_inferred(self):
        q={'A':np.zeros_like(self.t),'B':np.zeros_like(self.t)}
        self.assertEqual(release(self.t,q,**self.evidence)['status'],'not_covered')
        self.assertEqual(self.score(release_kind='held_contact')['status'],'not_covered')
        for s in (0.,-1.,True,float('nan'),float('inf')):
            with self.assertRaises(ValueError):release(self.t,q,requested_stroke_rad=s,**self.evidence)

    def test_output_observation_unchanged(self):
        q={'A':1.2*POSITION_BIN*np.sin(2*np.pi*25*self.t),'B':np.zeros_like(self.t)}
        old=legacy_release(self.t,q,observation='output81',**self.evidence)
        new=release(self.t,q,observation='output81',requested_stroke_rad=.1,**self.evidence)
        for key in old:
            if key != 'revision':self.assertEqual(old[key],new[key])

    def test_full_coverage_and_original_timestamps_required(self):
        for t in (self.t[1:],self.t[:-1],self.t[::20],np.r_[self.t[:100],self.t[99:]],self.t[::-1]):
            with self.assertRaises(ValueError):release(t,{'A':np.zeros_like(t),'B':np.zeros_like(t)},requested_stroke_rad=.1,**self.evidence)

    def test_resolution_floor_and_native_stationary_boundaries(self):
        pulse=np.maximum(0,1-abs(self.t-.02)/.02)
        for amount, good in ((2*POSITION_BIN-1e-8,True),(2*POSITION_BIN,True),(2*POSITION_BIN+1e-8,False)):
            q={'A':np.zeros_like(self.t),'B':amount*pulse}
            r=release(self.t,q,requested_stroke_rad=.001,**self.evidence)
            self.assertEqual(r['status']=='passed',good)
        for end,good in ((.498,True),(.5,True),(.502,False)):
            r=self.score(.003*(self.t<end))
            self.assertEqual(r['recovery']['B']['checks']['settling'],good)
            self.assertEqual(r['recovery']['B']['checks']['dwell'],good)
        for amount,good in ((POSITION_BIN-1e-8,True),(POSITION_BIN,True),(POSITION_BIN+1e-8,False)):
            r=self.score(amount*(self.t>4.5))
            self.assertEqual(r['recovery']['B']['checks']['median_drift'],good)
            b=np.zeros_like(self.t);b[-10:]=amount*np.tile([-1,1],5)
            r=self.score(b)
            self.assertEqual(r['recovery']['B']['checks']['terminal_range'],good)


if __name__=='__main__':unittest.main()
