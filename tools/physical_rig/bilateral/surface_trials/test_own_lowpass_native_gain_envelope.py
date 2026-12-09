"""Pure audit-envelope checks; no device access or hardware admission."""
import math
import unittest

import own_lowpass_native_gain_envelope as candidate
import ab_native_gain_envelope as legacy


class OwnLowpassEnvelopeTests(unittest.TestCase):
    def selected(self):
        return dict(candidate.FIXED_LOW_PASS, research_profile=candidate.PROFILE)

    def test_selected_requested_damping_and_velocity_ratio(self):
        parameters = self.selected()
        envelope = candidate.derive(parameters)
        self.assertEqual(parameters['local_damping'], .5)
        self.assertEqual(parameters['coupling_damping'], .25)
        self.assertEqual(envelope['kd_requested'], .8)
        self.assertEqual(envelope['kd_code'], 655)
        self.assertEqual(envelope['common_velocity_ratio'], .625)
        self.assertEqual(envelope['requested_velocity_limit'], .625*(.5+50/4095))
        self.assertEqual(envelope['decoded_velocity_limit'], .625*(.5+50/4095)+100/4095)

    def test_every_fixed_field_required_and_type_checked(self):
        for key, value in candidate.FIXED_LOW_PASS.items():
            missing = self.selected()
            del missing[key]
            with self.assertRaises(ValueError):
                candidate.derive(missing)
            wrong = self.selected()
            wrong[key] = (not value if isinstance(value, bool) else 'bad' if isinstance(value, str) else value+.01)
            with self.assertRaises(ValueError):
                candidate.derive(wrong)
            if not isinstance(value, (str, bool)):
                for bad in (True, math.nan, math.inf, str(value)):
                    wrong[key] = bad
                    with self.assertRaises(ValueError):
                        candidate.derive(wrong)

    def test_never_relabel_nominal_local_damping(self):
        changed = self.selected()
        changed['local_damping'] = .3
        with self.assertRaises(ValueError):
            candidate.derive(changed)
        changed = self.selected()
        changed['research_profile'] = 'surface_overrun_range_hf50_v1'
        self.assertEqual(candidate.derive(changed)['kd_code'], 819)

    def test_legacy_full_parameter_grid_unchanged(self):
        for k in (20., 200., 500., 1000.):
            for b in (.25, .5, 1., 1.5):
                for d in (0., .1, .25, .35):
                    for profile in (None, 'surface_overrun_range_hf50_v1'):
                        p = dict(stiffness=k, local_damping=b, coupling_damping=d)
                        if profile is not None:
                            p['research_profile'] = profile
                        self.assertEqual(candidate.derive(p), legacy.derive(p))

    def test_wire_and_requested_velocity_guards_remain_strict(self):
        envelope = candidate.derive(self.selected())
        codes, decoded = [32767, 2047, 0, 655, 2049], [0., 0., 0., 655*5/4095, 0.]
        self.assertTrue(candidate.active_wire_tuple_ok(codes, decoded, envelope))
        for index, value in ((2, 1), (2, False), (3, 819), (3, 654), (3, True)):
            changed = codes.copy()
            changed[index] = value
            self.assertFalse(candidate.active_wire_tuple_ok(changed, decoded, envelope))
        for sign in (-1, 1):
            self.assertTrue(candidate.requested_velocity_ok(sign*envelope['requested_velocity_limit'], envelope))
            self.assertFalse(candidate.requested_velocity_ok(sign*(envelope['requested_velocity_limit']+1e-6), envelope))
            too_fast = decoded.copy()
            too_fast[1] = sign*(envelope['decoded_velocity_limit']+1e-6)
            self.assertFalse(candidate.active_wire_tuple_ok(codes, too_fast, envelope))


if __name__ == '__main__':
    unittest.main()
