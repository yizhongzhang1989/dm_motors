import copy
import json
from pathlib import Path
import tempfile
import unittest

import current_trial_manifest as gate
from controller_parameter_preflight import reference


class ManifestTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        profile = self.root/'profile.py'
        profile.write_text("PROFILE_ID='load25'\nPROTOCOL='causal_negative_p123_active_current26_v1'\n"
                           "ENTRY_MIN,ENTRY_MAX=.022,.026\nFIRST_EXTRA=.025\nRETURN_END=20.5\n"
                           "P_CODE,D_CODE=123,1638\nDURATION=26.\nRELEASE_KIND='moving'\n"
                           "RELEASE_WINDOW=(25.55,25.9)\nCONTACT_HOLD_WINDOW=(12.,15.)\n"
                           "PLATEAU_WINDOWS=((12.,15.),)\n")
        parameters = dict(stiffness=1000., coupling_damping=.35, local_damping=1.5)
        p = self.root/'parameters.json'
        p.write_text(json.dumps(parameters))
        m = self.root/'measurement.json'
        measurement = dict(parameters=parameters, source_profile=reference(profile), profile_id='load25',
                           protocol='causal_negative_p123_active_current26_v1', fixed_input_duration=26.,
                           release_kind='causal_moving_after_contact', release_event_selected_online=True,
                           prospective_release_window=[25.55,25.9], metric_window_seconds=5.,
                           contact_hold_window=[12.,15.], plateau_windows=[[12.,15.]], free_windows=[[21.,25.5]])
        m.write_text(json.dumps(measurement))
        self.manifest = dict(schema=1, trial='AB758', positioning_trial='B646',
                             task_directory=str(self.root/'task'), hardware_directory=str(self.root/'capture'),
                             profile=reference(profile), parameters=reference(p), measurement=reference(m),
                             evaluators={}, history=[])

    def bind(self):
        current = gate.context(self.manifest)['binding']
        for role in gate.ROLES:
            self.write_adapter(role, current)

    def write_adapter(self, role, binding, suffix=''):
        path = self.root/(role+'.py')
        # Test declarations only; these fixtures are not real evaluators.
        path.write_text(f'CURRENT_BINDING={binding!r}\nEVALUATION_ROLE={role!r}\n'+suffix)
        self.manifest['evaluators'][role] = reference(path)

    def test_exact_context_and_selected_replay_arguments(self):
        self.bind()
        result = gate.check_execution(self.manifest)
        self.assertTrue(result['passed'])
        self.assertFalse(result['hardware_admission'])
        self.assertEqual(gate.replay_arguments(self.manifest), ['0.35','1.5','1.5','1000.0','1000.0'])
        self.assertEqual(gate.current_view(self.manifest)['additional_loading'], .025)

    def test_draft_missing_failure_path_cannot_pass_execution_gate(self):
        gate.context(self.manifest)
        with self.assertRaisesRegex(ValueError, 'seven'): gate.check_execution(self.manifest)
        self.bind()
        del self.manifest['evaluators']['source_abort_raw']
        with self.assertRaisesRegex(ValueError, 'seven'): gate.check_execution(self.manifest)

    def test_each_stale_binding_is_rejected(self):
        self.bind()
        for key, wrong in [('trial','AB755'), ('positioning_trial','B643'),
                           ('protocol','fixed_negative_p123_active_current26_v1'),
                           ('task_directory','/old/task'), ('hardware_directory','/old/capture'),
                           ('replay_gains',[.35,1.2,1.2,1000.,1000.])]:
            current = gate.context(self.manifest)['binding']
            current[key] = wrong
            self.write_adapter('source_abort_raw', current)
            with self.assertRaisesRegex(ValueError, 'stale', msg=key): gate.check_execution(self.manifest)

    def test_changed_hash_and_reassigned_contract_rejected(self):
        self.bind()
        path = Path(self.manifest['evaluators']['held']['path'])
        with path.open('a') as h: h.write('CURRENT_BINDING={}\n')
        with self.assertRaisesRegex(ValueError, 'changed'): gate.check_execution(self.manifest)
        self.manifest['evaluators']['held'] = reference(path)
        with self.assertRaisesRegex(ValueError, 'Repeated'): gate.check_execution(self.manifest)
        self.write_adapter('held',gate.context(self.manifest)['binding'],"CURRENT_BINDING['trial']='AB1'\n")
        with self.assertRaisesRegex(ValueError, 'mutation'): gate.check_execution(self.manifest)

    def test_observation_and_actual_parameters_must_match(self):
        path = Path(self.manifest['measurement']['path'])
        original = gate.read(path)
        for mode in ('parameters','window','protocol','profile'):
            m = copy.deepcopy(original)
            if mode == 'parameters': m['parameters']['local_damping'] = 1.2
            elif mode == 'window': m['plateau_windows'] = [[11.5,14.5]]
            elif mode == 'protocol': m['protocol'] = 'fixed_negative_p123_active_current26_v1'
            else: m['profile_id'] = 'old'
            path.write_text(json.dumps(m)); self.manifest['measurement'] = reference(path)
            with self.assertRaises(ValueError, msg=mode): gate.context(self.manifest)

    def test_measurement_hash_is_enforced_centrally_without_source_hash_cycle(self):
        self.bind()
        binding = gate.context(self.manifest)['binding']
        self.assertEqual(binding['measurement'], {'path': self.manifest['measurement']['path']})
        path = Path(self.manifest['measurement']['path'])
        m = gate.read(path)
        m['provenance_note'] = 'updated provenance, same numeric contract'
        path.write_text(json.dumps(m))
        with self.assertRaisesRegex(ValueError, 'changed'): gate.check_execution(self.manifest)
        self.manifest['measurement'] = reference(path)
        self.assertEqual(gate.context(self.manifest)['binding'], binding)
        self.assertTrue(gate.check_execution(self.manifest)['passed'])

    def test_legacy_merge_or_conflicting_generated_view_rejected(self):
        bad = dict(self.manifest, task='old fixed cycle')
        with self.assertRaisesRegex(ValueError, 'schema'): gate.context(bad)
        for key, value in [('source_protocol','fixed'), ('additional_loading',.035),
                           ('AB_entry_clearance',[.17,.19]), ('positioning_trial','B643')]:
            view = gate.current_view(self.manifest); view[key] = value
            with self.assertRaisesRegex(ValueError, 'conflicts'): gate.check_view(self.manifest,view)

    def test_role_swap_duplicate_entry_and_duplicate_json_rejected(self):
        self.bind()
        self.manifest['evaluators']['held'] = self.manifest['evaluators']['approach']
        with self.assertRaisesRegex(ValueError, 'Distinct'): gate.check_execution(self.manifest)
        path = self.root/'duplicate.json'; path.write_text('{"trial":"AB1","trial":"AB2"}')
        with self.assertRaisesRegex(ValueError,'Duplicate'): gate.read(path)


if __name__ == '__main__':
    unittest.main()
