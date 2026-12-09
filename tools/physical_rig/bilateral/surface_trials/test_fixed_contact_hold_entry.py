import unittest
from build_unloaded_runtime import reference
import bounded_contact_fixed_hold26 as source
import bounded_k200_contact26 as prior
import unloaded_runtime_context as runtime
from test_positive_k200_separated_cycle import CompleteStaticEntryTest as _Static


class FixedHoldEntryTest(unittest.TestCase):
    def test_exact_profile_and_finite_parameter_selection(self):
        base=dict(profile_id=source.PROFILE_ID,role='active',clearance=.2,
            source_profile=reference(source.__file__),source_geometry=reference(source.__file__))
        for digest in runtime.BOUNDED_CONTACT_PARAMETER_HASHES:
            value=dict(base,parameter_reference=dict(path='/unused',sha256=digest))
            self.assertEqual(runtime.profile_scope(value),(source.PROTOCOL,source.FACE))
            for change in [dict(role='passive'),dict(clearance=.194),dict(clearance=.206),
                dict(source_profile=reference(prior.__file__)),dict(source_geometry=reference(prior.__file__))]:
                with self.subTest(digest=digest,change=change),self.assertRaises(ValueError):
                    runtime.profile_scope(dict(value,**change))
        self.assertEqual(runtime.BOUNDED_PROGRAMS[source.PROFILE_ID],runtime.COMPLETE_FIXED_HOLD_PROGRAM_SHA)
        self.assertNotEqual(runtime.BOUNDED_PROGRAMS[source.PROFILE_ID],runtime.BOUNDED_PROGRAMS[prior.PROFILE_ID])

    def test_nominal_geometry_and_every_original_knot_unchanged(self):
        for gap in (.195,.2,.205):
            for i in range(13001):self.assertEqual(source.target_at(i,52000,gap),prior.target_at(i,52000,gap))
        positions={1:6.,2:source.UPPER-.2,3:8.};a=source.entry(positions);b=prior.entry(positions)
        for key in b:
            if key not in ('profile_id','protocol','release_face'):self.assertEqual(a[key],b[key])
        self.assertEqual(a['hold_reference_policy']['start_seconds'],10.)
        self.assertTrue(a['hold_reference_policy']['commit_after_publication'])


class FixedHoldStaticEntryTest(_Static):
    def profile(self):
        value=super().profile();value['profile_id']=source.PROFILE_ID;return value


del _Static
if __name__=='__main__':unittest.main()
