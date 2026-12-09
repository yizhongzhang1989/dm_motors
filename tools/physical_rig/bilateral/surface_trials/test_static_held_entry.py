"""Frozen-pose admission regressions using saved paired32 data; no rig I/O."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from build_unloaded_runtime import reference
from unloaded_runtime_context import read, HELD_PROFILE_ID
import static_held_entry as static
import unloaded_task_context as task

SAVED = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/'
             'resume-20261118-contact/session1605-positive-return001/AC095/entry/capture/ENTRY.json')
BIN = 25/65535


class StaticHeldEntryTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.entry = read(reference(SAVED))
        self.result = read(self.entry['result'])
        self.initial = read(self.result['after'])
        self.config = read(self.entry['configuration'])
        self.phase = dict(entry_policy=static.VERSION, admission_scope='direct_held_release_only',
                          maximum_B_calls=1, maximum_AB_calls=1, maximum_AC_calls=0,
                          phase_start=read(self.result['before'])['checked_at']-1,
                          hardware_admission=False)
        self.prepare()

    def write(self, name, value):
        path = self.root/name
        path.write_text(json.dumps(value))
        return reference(path)

    def prepare(self):
        self.contract_ref = self.write('contract.json', self.phase)
        self.config.update(execution_contract=self.contract_ref, hardware_admission=False)
        self.entry.update(configuration=self.write('config.json', self.config), software_fixture=True,
                          result=self.write('result.json', self.result))
        self.entry_ref = self.write('entry.json', self.entry)

    def profile(self):
        value = static.derive(self.entry_ref, self.contract_ref)
        return dict(role='active', profile_id=HELD_PROFILE_ID, provenance=dict(
            software_fixture=True, execution_contract=self.contract_ref,
            entry_policy=static.VERSION, static_entry=self.write('static.json', value)))

    def shift(self, a, c):
        current = copy.deepcopy(self.initial)
        for port, delta in [('8081', a), ('8088', c)]:
            state = current['snapshot'][port]['state']
            code = static._code(state['native_position'])+delta
            state['native_position'] = code*BIN-12.5
        return current

    def test_explicit_static_scope_has_no_dynamic_branch_claim(self):
        result = task.verify_loaded_entry(self.initial, self.profile())
        self.assertTrue(result['passed'])
        self.assertFalse(result['dynamic_branch_qualified'])
        self.assertFalse(result['contact_qualified'])
        self.assertFalse(result['hardware_admission'])

    def test_original_individual_and_sum_pose_limits(self):
        profile = self.profile()
        for a, c in [(2, 0), (0, -2), (2, -2)]:
            self.assertTrue(static.verify(self.shift(a, c), profile)['passed'])
        for a, c in [(3, 0), (0, -3), (2, 1), (-2, -1)]:
            with self.assertRaisesRegex(ValueError, 'drift'):
                static.verify(self.shift(a, c), profile)

    def test_cannot_reanchor_a_changed_reference(self):
        profile = self.profile()
        value = read(profile['provenance']['static_entry'])
        value['frozen'] = static.frozen_state(self.shift(3, 0))
        profile['provenance']['static_entry'] = self.write('changed.json', value)
        with self.assertRaisesRegex(ValueError, 'changed'):
            static.verify(self.shift(3, 0), profile)

    def test_retrospective_acquisition_rejected(self):
        self.phase['phase_start'] = self.result['finished']+1
        self.prepare()
        with self.assertRaisesRegex(ValueError, 'prospective'):
            static.derive(self.entry_ref, self.contract_ref)

    def test_missing_raw_row_or_active_acquisition_rejected(self):
        original = copy.deepcopy(self.result)
        for key, value in [('script_enable_requests', 1), ('script_write_requests', 1),
                           ('rows', original['rows'][:-1]), ('script_read_requests', 63),
                           ('problem', 'incomplete')]:
            self.result = dict(original, **{key: value}); self.prepare()
            with self.assertRaises(ValueError):
                static.derive(self.entry_ref, self.contract_ref)
        self.result = copy.deepcopy(original)
        self.result['summary']['current_geometry_checks'].pop(); self.prepare()
        with self.assertRaisesRegex(ValueError, 'raw observations'):
            static.derive(self.entry_ref, self.contract_ref)

    def test_hardware_cannot_consume_fixture(self):
        profile = self.profile(); profile['provenance']['software_fixture'] = False
        with self.assertRaisesRegex(ValueError, 'Software entry'):
            static.verify(self.initial, profile)

    def test_wrong_profile_policy_or_contract_rejected(self):
        profile = self.profile()
        for change in [dict(profile_id='free_burden_v4'), dict(role='passive')]:
            with self.assertRaises(ValueError):
                static.verify(self.initial, dict(profile, **change))
        wrong = copy.deepcopy(profile); wrong['provenance']['entry_policy'] = 'unknown'
        with self.assertRaisesRegex(ValueError, 'Unselected'):
            task.verify_loaded_entry(self.initial, wrong)
        wrong = copy.deepcopy(profile); wrong['provenance']['execution_contract'] = {'path': '/none', 'sha256': '0'*64}
        with self.assertRaisesRegex(ValueError, 'another execution'):
            static.verify(self.initial, wrong)

    def test_freshness_and_disabled_requirements_remain(self):
        profile = self.profile()
        for change in [dict(status=1), dict(active_source='active'), dict(feedback_age=.1)]:
            current = copy.deepcopy(self.initial); current['snapshot']['8081']['state'].update(change)
            with self.assertRaises(ValueError):
                static.verify(current, profile)

    def test_legacy_policy_still_calls_original_gate(self):
        with patch.object(task, 'verify_directional_entry', return_value={'legacy': True}) as old:
            self.assertEqual(task.verify_loaded_entry(self.initial, {}), {'legacy': True})
            old.assert_called_once_with(self.initial, {})


if __name__ == '__main__':
    unittest.main()
