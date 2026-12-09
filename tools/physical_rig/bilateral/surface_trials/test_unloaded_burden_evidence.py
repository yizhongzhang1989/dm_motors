"""Numerical/adversarial tests, with no ROS or hardware operations."""
import copy
import hashlib
import importlib.util
import os
import unittest
from pathlib import Path
import numpy as np
import free_burden_start_reverse26 as profile
import unloaded_burden_evidence as measure

MATCHING = Path(os.environ.get('DM_BURDEN_MATCHING_MODULE',
    '/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session1540-current-free-burden-plan001/matched_burden_window_v2.py'))
spec = importlib.util.spec_from_file_location('frozen_burden_matching', MATCHING)
matching = importlib.util.module_from_spec(spec)
spec.loader.exec_module(matching)
PARAMS = dict(stiffness=20., local_damping=.8, coupling_damping=.35)


def capture(name, active, go):
    t = np.arange(-.02, 26.022, .002)
    d = np.array([profile.displacement(float(np.clip(x, 0, 26)), .3) for x in t])
    velocity = np.gradient(d, t)
    samples = {}
    for axis, origin, sign in ((1, 6.4, -1), (2, -329.3, -1 if active else 0), (3, 7.7, 1)):
        torque = np.sign(velocity)*(.12 if active else .1) if axis == 3 else np.zeros(len(t))
        samples[axis] = np.column_stack((t, origin+sign*d, sign*velocity, torque, np.full(len(t), 24.)))
    output = {a: samples[a][::5, :2].copy() for a in (1, 3)}
    # Keep a complete right bracket at the exact end of the whole source.
    result = dict(id=name, samples=samples, output=output, profile_id=profile.PROFILE_ID,
                  evidence={k: True for k in measure.REQUIRED_EVIDENCE}, parameters=PARAMS.copy() if active else None,
                  capture_sha256=hashlib.sha256(name.encode()).hexdigest(), go_monotonic=go)
    if active:
        result['a_effort'] = np.column_stack((t, np.zeros(len(t)), np.full(len(t), -.01),
                                             np.full(len(t), .01), np.full(len(t), .01)))
    return result


class BurdenTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.a, cls.p = capture('active', True, 1000.), capture('passive', False, 2000.)

    def pair(self, active=None, passive=None):
        return measure.assess_pair(active or self.a, passive or self.p, matching_assess=matching.assess)

    def test_exact_finite_source_and_existing_geometry(self):
        t = np.arange(13001)/500
        x = np.array([profile.displacement(float(v), .3) for v in t])
        self.assertAlmostEqual(x.min(), -64*measure.POSITION_BIN, places=12)
        self.assertAlmostEqual(x.max(), .1575, places=12)
        self.assertAlmostEqual(x[-1], -64*measure.POSITION_BIN, places=12)
        self.assertLessEqual(max(abs(np.diff(x)))*500, profile.NOMINAL_SPEED_MAX+1e-10)
        rows = [profile.target_at(i, 52950, .3) for i in range(13001)]
        self.assertAlmostEqual(rows[-1]['position']-rows[0]['position'], -64*measure.POSITION_BIN)
        self.assertTrue(all(int(v['kp']*4095/500) == 82 and int(v['kd']*4095/5) == 2457 for v in rows))
        profile.entry({1: 6.4, 2: profile.UPPER-.3, 3: 7.7})
        with self.assertRaises(ValueError):
            profile.entry({1: 6.4, 2: profile.UPPER-.024, 3: 7.7})
        with self.assertRaises(ValueError):
            profile.target_at(13001, 52950, .3)

    def test_complete_matched_pair(self):
        r = self.pair()
        self.assertTrue(r['passed'])
        self.assertFalse(r['lightness_qualified'])
        self.assertEqual([x['window'] for x in r['windows']], [[0., 1.9], [4.6, 6.4], [14., 16.]])
        self.assertTrue(all(x['matching_eligible'] for x in r['windows']))

    def test_reported_quantization_changes_decision(self):
        a = copy.deepcopy(self.a)
        mask = (a['samples'][3][:, 0] >= 4.5) & (a['samples'][3][:, 0] <= 6.5)
        a['samples'][3][mask, 3] = .145  # .045 increment, but .054768 with quantization.
        r = self.pair(a)
        self.assertLess(r['windows'][1]['C_increment_Nm'], .05)
        self.assertFalse(r['windows'][1]['numeric_passed'])

    def test_single_sample_peak_not_averaged_away(self):
        a = copy.deepcopy(self.a)
        i = np.argmin(abs(a['samples'][3][:, 0]-14.7))
        a['samples'][3][i, 3] = -.35
        r = self.pair(a)
        self.assertTrue(r['windows'][2]['matching_eligible'])
        self.assertFalse(r['windows'][2]['numeric_passed'])

    def test_A_resistance_and_different_limits(self):
        a = copy.deepcopy(self.a)
        a['a_effort'][:, 3:5] = .04
        r = self.pair(a)
        self.assertTrue(r['windows'][0]['numeric_passed'])
        self.assertFalse(r['windows'][1]['numeric_passed'])

    def test_matching_cannot_be_bypassed_by_good_torque(self):
        a = copy.deepcopy(self.a)
        a['samples'][1][:, 1] += .03
        r = self.pair(a)
        self.assertTrue(all(x['numeric_passed'] for x in r['windows']))
        self.assertFalse(r['passed'])

    def test_equal_subquantization_motion_is_not_a_valid_pair(self):
        a, p = copy.deepcopy(self.a), copy.deepcopy(self.p)
        for cap in (a, p):
            for axis in (1, 3):
                x = cap['samples'][axis]
                origin = x[0, 1]
                x[:, 1] = origin+(x[:, 1]-origin)*.001
        r = self.pair(a, p)
        self.assertTrue(all(x['numeric_passed'] for x in r['windows']))
        self.assertFalse(r['passed'])

    def test_missing_output_bin_native_bracket_and_feedback_gap(self):
        a = copy.deepcopy(self.a)
        a['output'][1] = a['output'][1][a['output'][1][:, 0] < 12.8]
        self.assertFalse(self.pair(a)['passed'])
        a = copy.deepcopy(self.a)
        a['samples'][1] = a['samples'][1][a['samples'][1][:, 0] < 26.]
        with self.assertRaises(ValueError): self.pair(a)
        a = copy.deepcopy(self.a)
        t = a['samples'][1][:, 0]
        a['samples'][1] = a['samples'][1][(t < .8) | (t > .84)]
        with self.assertRaises(ValueError): self.pair(a)

    def test_whole_free_trace_and_preconditioning_required(self):
        a = copy.deepcopy(self.a)
        a['samples'][2][8000, 1] = profile.UPPER-.02  # Outside metric windows still fails.
        self.assertFalse(self.pair(a)['passed'])
        a = copy.deepcopy(self.a)
        a['samples'][3][np.argmin(abs(a['samples'][3][:, 0]-13.7)), 1] += .01
        self.assertFalse(self.pair(a)['passed'])

    def test_settled_position_keeps_quantized_velocity_diagnostic(self):
        a = copy.deepcopy(self.a)
        for axis in (1, 3):
            x = a['samples'][axis]
            for begin, end in profile.PRECONDITION_WINDOWS:
                mask = (x[:, 0] >= begin) & (x[:, 0] <= end)
                x[mask, 2] = .06105006105006083
        result = self.pair(a)
        self.assertTrue(result['passed'])
        self.assertTrue(all(r['reported_speed_peak_rad_s'] > measure.VELOCITY_BIN
                            for r in result['preconditions']['active']))
        x = a['samples'][1]
        x[np.argmin(abs(x[:, 0]-.2)), 1] += 3*measure.POSITION_BIN
        self.assertFalse(self.pair(a)['passed'])

    def test_raw_eligibility_and_profile_required(self):
        for key in measure.REQUIRED_EVIDENCE:
            a = copy.deepcopy(self.a);a['evidence'][key] = False
            self.assertFalse(self.pair(a)['passed'], key)
        a = copy.deepcopy(self.a);a['profile_id'] = 'historical-contact-input'
        self.assertFalse(self.pair(a)['passed'])

    def test_three_independent_pairs_same_setting(self):
        pairs = []
        for i in range(3):
            a, p = copy.deepcopy(self.a), copy.deepcopy(self.p)
            for j, x in enumerate((a, p)):
                x['id'] += str(i);x['capture_sha256'] = hashlib.sha256(x['id'].encode()).hexdigest()
                x['go_monotonic'] += 100*i+j
            pairs.append(self.pair(a, p))
        self.assertTrue(measure.assess_cohort(pairs, expected_active_parameters=PARAMS)['passed'])
        bad = copy.deepcopy(pairs);bad[2]['capture_sha256'] = bad[0]['capture_sha256']
        with self.assertRaises(ValueError): measure.assess_cohort(bad, expected_active_parameters=PARAMS)
        bad = copy.deepcopy(pairs);bad[1]['active_parameters']['local_damping'] = 1.5
        self.assertFalse(measure.assess_cohort(bad, expected_active_parameters=PARAMS)['passed'])
        with self.assertRaises(ValueError): measure.assess_cohort(pairs[:2], expected_active_parameters=PARAMS)

    def test_actual_TX_peak_between_feedback_is_retained(self):
        feedback = '137fff7ff7ff1818'
        def tx(ff):
            return bytes((0x7f, 0xff, 0x7f, 0xf0, 0, 0, ff>>8, ff&255)).hex()
        rows = [dict(kind='RX', id=0, ns=1000000000, data=feedback),
                dict(kind='TX', id=1, ns=1000100000, data=tx(2047)),
                dict(kind='TX', id=1, ns=1000200000, data=tx(2100)),
                dict(kind='TX', id=1, ns=1000300000, data=tx(2047)),
                dict(kind='RX', id=0, ns=1002000000, data=feedback)]
        # Axis1 active feedback has0x11; C's0x13 must never supply A's position.
        rows[0]['data'] = rows[-1]['data'] = '11'+feedback[2:]
        effort = measure.command_effort_trace(rows, go=1.)
        self.assertEqual(len(effort), 4)
        self.assertGreater(max(effort[:, 4]), .25)
        self.assertLess(effort[0, 4], .005)
        rows[-1]['ns'] = 1040000000
        with self.assertRaises(ValueError): measure.command_effort_trace(rows, go=1.)


if __name__ == '__main__':
    unittest.main()
