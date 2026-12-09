"""The bounded contact fixture accepts only its finite selected parameters."""
import unittest
from build_unloaded_runtime import reference
import bounded_k200_contact26 as source
import positive_k200_causal_cycle26 as prior
import unloaded_runtime_context as runtime
from test_positive_k200_separated_cycle import CompleteStaticEntryTest as _Static


class BoundedContactScopeTest(unittest.TestCase):
    def test_finite_remaining_settings_only_on_bounded_input(self):
        base = dict(profile_id=source.PROFILE_ID, role='active', clearance=.2,
            source_profile=reference(source.__file__), source_geometry=reference(source.__file__))
        self.assertEqual(len(runtime.BOUNDED_CONTACT_PARAMETER_HASHES), 4)
        for digest in runtime.BOUNDED_CONTACT_PARAMETER_HASHES:
            profile = dict(base, parameter_reference=dict(path='/unused', sha256=digest))
            with self.subTest(digest=digest):
                self.assertEqual(runtime.profile_scope(profile), (source.PROTOCOL, source.FACE))
                with self.assertRaises(ValueError):
                    runtime.profile_scope(dict(profile, role='passive'))
                if digest != runtime.COMPLETE_K200_LOCAL08_PARAMETERS_SHA:
                    with self.assertRaises(ValueError):
                        runtime.profile_scope(dict(profile, profile_id=prior.PROFILE_ID,
                            source_profile=reference(prior.__file__), source_geometry=reference(prior.__file__)))
        for digest in (runtime.HELD_K200_PARAMETERS_SHA, '0'*64,
                       '3ecd146d36d61a70ca01b1212d4dfca7f296f7c5d99965cd5d020e634cfc7f9b'):
            with self.subTest(rejected=digest), self.assertRaises(ValueError):
                runtime.profile_scope(dict(base, parameter_reference=dict(path='/unused', sha256=digest)))

    def test_source_parameter_and_role_cannot_be_mixed(self):
        profile = dict(profile_id=source.PROFILE_ID, role='active', clearance=.2,
            parameter_reference=dict(path='/unused', sha256=runtime.COMPLETE_K200_LOCAL08_PARAMETERS_SHA),
            source_profile=reference(source.__file__), source_geometry=reference(source.__file__))
        self.assertEqual(runtime.profile_scope(profile), (source.PROTOCOL, source.FACE))
        for change in (dict(profile_id=prior.PROFILE_ID), dict(role='passive'),
                       dict(source_profile=reference(prior.__file__)),
                       dict(source_geometry=reference(prior.__file__)),
                       dict(parameter_reference=dict(path='/unused', sha256=runtime.HELD_K200_PARAMETERS_SHA)),
                       dict(clearance=.1949), dict(clearance=.2051)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                runtime.profile_scope(dict(profile, **change))


class BoundedContactStaticEntryTest(_Static):
    def profile(self):
        value = super().profile()
        value['profile_id'] = source.PROFILE_ID
        return value


del _Static

if __name__ == '__main__':
    unittest.main()
