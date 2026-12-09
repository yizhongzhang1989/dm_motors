"""Finite input and admission regressions; no process, ROS or CAN operations."""
import copy
from pathlib import Path
import unittest
from unittest.mock import patch

from build_unloaded_runtime import reference
import positive_k200_separated_cycle26 as source
import unloaded_runtime_context as runtime
import static_held_entry as static
import unloaded_task_context as task
import static_entry_profile as reader_profile
from test_static_held_entry import StaticHeldEntryTest as _SavedEntry


class SeparatedInputTest(unittest.TestCase):
    def test_existing_lower_local_setting_is_complete_active_only(self):
        profile = dict(profile_id=source.PROFILE_ID, role='active', clearance=.2,
            parameter_reference=dict(path='/unused', sha256=runtime.COMPLETE_K200_LOCAL08_PARAMETERS_SHA),
            source_profile=reference(source.__file__), source_geometry=reference(source.__file__))
        self.assertEqual(runtime.profile_scope(profile), (source.PROTOCOL, source.FACE))
        self.assertEqual(runtime.PARAMETER_HASHES[runtime.COMPLETE_K200_LOCAL08_PARAMETERS_SHA], (.8, .35))
        self.assertNotIn(runtime.COMPLETE_K200_LOCAL08_PARAMETERS_SHA, runtime.HELD_PARAMETER_HASHES)
        for wrong in runtime.PROTOCOLS:
            if wrong != source.PROFILE_ID:
                with self.assertRaises(ValueError):
                    runtime.profile_scope(dict(profile, profile_id=wrong))
        with self.assertRaises(ValueError):
            runtime.profile_scope(dict(profile, role='passive'))
        for digest in ('0'*64, runtime.HELD_PARAMETERS_SHA, runtime.HELD_K1000_PARAMETERS_SHA):
            with self.assertRaises(ValueError):
                runtime.profile_scope(dict(profile, parameter_reference=dict(path='/unused', sha256=digest)))

    def test_whole_trajectory_and_native_encoding(self):
        for gap in (.195, .2, .205):
            values = [source.displacement(i/500., gap) for i in range(13001)]
            self.assertEqual(values[0], 0.)
            self.assertTrue(all(abs(v) < .4-2*source.POSITION_BIN for v in values))
            self.assertLessEqual(max(abs(b-a)*500 for a, b in zip(values, values[1:])), .060000001)
            self.assertTrue(all(values[i] == -(gap+.060) for i in range(5000, 7751)))
            self.assertAlmostEqual(gap+values[10500], .130)
            self.assertAlmostEqual(values[12750]-values[10500], .270)
            previous = None
            for i in range(13001):
                t = source.target_at(i, 52700, gap)
                code = int((t['position']+12.5)*65535/25)
                self.assertEqual(code, 52700+round(values[i]/source.POSITION_BIN))
                self.assertEqual(int(t['kp']*4095/500), 82)
                self.assertEqual(int(t['kd']*4095/5), 1638)
                if previous is not None:
                    self.assertLessEqual(abs(code-previous), 1)
                previous = code

    def test_original_spatial_and_speed_limits(self):
        positions = {1: 6.56, 2: source.UPPER-.2, 3: 7.61}
        d = source.entry(positions)
        self.assertEqual(d['free_response_window'], [21., 25.5])
        self.assertEqual(d['contact_hold_window'], [12., 15.])
        self.assertFalse(d['contact_proven'])
        self.assertFalse(d['hardware_admission'])
        for axis in (1, 2, 3):
            low, high = source.physical_bounds(axis, positions[axis])
            for value in (low-1e-6, high+1e-6):
                with self.assertRaises(ValueError):
                    source.check_sample(axis, value, positions[axis], 0.)
        with self.assertRaises(ValueError):
            source.check_sample(2, source.UPPER-.02, positions[2], .200001)
        with self.assertRaises(ValueError):
            source.check_sample(1, positions[1], positions[1], .500001)

    def test_scope_rejects_wrong_parameter_source_role_and_geometry(self):
        profile = dict(profile_id=source.PROFILE_ID, role='active', clearance=.2,
            parameter_reference=dict(path='/unused', sha256=runtime.HELD_K200_PARAMETERS_SHA),
            source_profile=reference(source.__file__), source_geometry=reference(source.__file__))
        self.assertEqual(runtime.profile_scope(profile), (source.PROTOCOL, source.FACE))
        for changes in [dict(role='passive'), dict(clearance=.194999), dict(clearance=.205001),
                        dict(clearance=float('nan')), dict(clearance=True),
                        dict(parameter_reference=dict(path='/unused', sha256=runtime.HELD_K1000_PARAMETERS_SHA)),
                        dict(source_geometry=dict(path='/unused', sha256='0'*64))]:
            with self.assertRaises(ValueError):
                runtime.profile_scope(dict(profile, **changes))
        for index, anchor, gap in [(13001,52700,.2),(-1,52700,.2),(True,52700,.2),
                                    (0,65535,.2),(5000,0,.2),(0,52700,float('inf'))]:
            with self.assertRaises(ValueError):source.target_at(index,anchor,gap)


class CompleteStaticEntryTest(_SavedEntry):
    def prepare(self):
        self.phase.update(entry_policy=static.COMPLETE_VERSION,
                          admission_scope='positive_K200_complete_cycle_only', maximum_B_calls=0)
        super().prepare()

    def profile(self):
        value = static.derive(self.entry_ref, self.contract_ref)
        return dict(role='active', profile_id=runtime.COMPLETE_K200_ID, provenance=dict(
            software_fixture=True, execution_contract=self.contract_ref,
            entry_policy=static.COMPLETE_VERSION, static_entry=self.write('static.json', value)))

    def test_held_reference_cannot_admit_complete_cycle(self):
        profile = self.profile()
        value = runtime.read(profile['provenance']['static_entry'])
        value['version'] = static.VERSION
        profile['provenance']['static_entry'] = self.write('wrong-policy.json', value)
        with self.assertRaisesRegex(ValueError, 'another contact policy'):
            static.verify(self.initial, profile)

    def test_complete_policy_cannot_claim_held_scope(self):
        self.phase['admission_scope'] = 'direct_held_release_only'
        self.contract_ref = self.write('wrong-scope.json', self.phase)
        with self.assertRaisesRegex(ValueError, 'selected-contact'):
            static.derive(self.entry_ref, self.contract_ref)

    def test_actual_task_entry_routes_to_complete_static_policy(self):
        initial = copy.deepcopy(self.initial)
        initial['snapshot']['8082']['state']['position'] = source.UPPER-.2
        profile = self.profile()
        profile['anchor'] = round((initial['snapshot']['8088']['state']['native_position']+12.5)/source.POSITION_BIN)
        config = dict(role='active', profile=profile,
                      entry_result=dict(after=self.write('task-after.json', initial)))
        with patch.object(task, 'configuration', return_value=config), patch.object(
                task.importlib, 'import_module', return_value=source), patch.object(
                task, 'verify_paired_baseline', side_effect=AssertionError('Wrong unloaded-pair policy')):
            self.assertTrue(task.verify_entry(initial))
            moved = copy.deepcopy(initial)
            moved['snapshot']['8088']['state']['native_position'] += 3*source.POSITION_BIN
            with self.assertRaises(ValueError):task.verify_entry(moved)

    def test_planless_reader_accepts_only_matching_explicit_scope(self):
        fresh = self.write('reader-fresh.json', self.initial)
        profile = dict(schema=1, profile_id=reader_profile.PROFILE_ID, role='active',
            anchor=round((self.initial['snapshot']['8088']['state']['native_position']+12.5)/source.POSITION_BIN),
            hardware_admission=False, provenance=dict(read_only=True, no_motion_permitted=True, fresh=fresh))
        self.assertEqual(reader_profile.validate(profile, self.phase), self.initial)
        wrong = dict(self.phase, admission_scope='direct_held_release_only')
        with self.assertRaises(ValueError):reader_profile.validate(profile, wrong)
        with self.assertRaises(ValueError):reader_profile.validate(dict(profile, plan={}), self.phase)


del _SavedEntry  # unittest must not also collect the imported base class here.

if __name__ == '__main__':
    unittest.main()
