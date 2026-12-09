"""Exact retained waveform and admission for causal K200 release; no hardware."""
import unittest

from build_unloaded_runtime import reference
import positive_k200_causal_cycle26 as causal
import positive_k200_separated_cycle26 as fixed
import unloaded_runtime_context as runtime
from test_positive_k200_separated_cycle import CompleteStaticEntryTest as _Static


class CausalInputTest(unittest.TestCase):
    def test_every_native_knot_matches_previous_fixed_input(self):
        for gap in (.195, .2, .205):
            for anchor in (40000, 52700):
                for index in range(13001):
                    self.assertEqual(causal.target_at(index, anchor, gap),
                                     fixed.target_at(index, anchor, gap))
        positions = {1: 6.56, 2: causal.UPPER-.2, 3: 7.61}
        old_entry, new_entry = fixed.entry(positions), causal.entry(positions)
        for key in ('profile_id', 'protocol', 'release_face'):
            old_entry.pop(key)
            new_entry.pop(key)
        self.assertEqual(new_entry, old_entry)
        self.assertEqual(causal.RELEASE_WINDOW, (25.55, 25.9))
        self.assertEqual(causal.entry(positions)['free_response_window'], [21., 25.5])

    def test_selected_scope_cannot_mix_profiles_or_parameters(self):
        profile = dict(profile_id=causal.PROFILE_ID, role='active', clearance=.2,
            parameter_reference=dict(path='/unused', sha256=runtime.COMPLETE_K200_LOCAL08_PARAMETERS_SHA),
            source_profile=reference(causal.__file__), source_geometry=reference(causal.__file__))
        self.assertEqual(runtime.profile_scope(profile), (causal.PROTOCOL, causal.FACE))
        for change in (dict(profile_id=fixed.PROFILE_ID), dict(role='passive'),
                       dict(source_profile=reference(fixed.__file__)),
                       dict(source_geometry=reference(fixed.__file__)),
                       dict(parameter_reference=dict(path='/unused', sha256=runtime.HELD_K200_PARAMETERS_SHA)),
                       dict(clearance=.1949), dict(clearance=.2051)):
            with self.assertRaises(ValueError):
                runtime.profile_scope(dict(profile, **change))


class CausalStaticEntryTest(_Static):
    def profile(self):
        value = super().profile()
        value['profile_id'] = causal.PROFILE_ID
        return value


del _Static

if __name__ == '__main__':
    unittest.main()
