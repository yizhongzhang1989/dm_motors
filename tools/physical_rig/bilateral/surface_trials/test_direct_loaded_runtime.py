"""Retained direct-loaded source/entry checks; saved captures, no hardware I/O."""
import copy
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from build_unloaded_runtime import reference
import unloaded_runtime_context as runtime
import unloaded_task_context as task


class DirectLoadedRuntimeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root=os.environ.get('DIRECT_LOADED_TEST_ROOT')
        if not root:raise unittest.SkipTest('Retained rig evidence root not selected')
        cls.root=Path(root)
        cls.profile=runtime.read(reference(cls.root/'full-entry-fixture/profile/PROFILE.json'))
        cls.reference=cls.profile['provenance']['directional_reference']
        witness=runtime.read(cls.reference)
        cls.initial=runtime.read(runtime.read(witness['evidence']['hardware'])['fresh'])

    def test_exact_profile_and_clearance_boundaries(self):
        for clearance in (.022,.024,.026):
            value=dict(self.profile,clearance=clearance)
            self.assertEqual(runtime.profile_scope(value),runtime.PROTOCOLS[runtime.HELD_PROFILE_ID])

    def test_invalid_clearance_and_wrong_role_or_parameters(self):
        for clearance in (.021999,.026001,float('nan'),float('inf'),True):
            with self.subTest(clearance=clearance),self.assertRaises(ValueError):
                runtime.profile_scope(dict(self.profile,clearance=clearance))
        for updates in [dict(role='passive'),dict(profile_id='other'),
                        dict(parameter_reference=dict(path='/unused',sha256='0'*64))]:
            with self.assertRaises(ValueError):runtime.profile_scope(dict(self.profile,**updates))

    def test_changed_source_and_geometry_rejected(self):
        for name in ('source_profile','source_geometry'):
            value=copy.deepcopy(self.profile);value[name]['sha256']='0'*64
            with self.assertRaises(ValueError):runtime.profile_scope(value)
        with tempfile.TemporaryDirectory()as d:
            p=Path(d)/'source.py';p.write_text('changed')
            value=copy.deepcopy(self.profile);value['source_profile']['path']=str(p)
            with self.assertRaisesRegex(ValueError,'changed'):runtime.profile_scope(value)

    def test_saved_directional_pose_and_original_two_code_bound(self):
        result=task.verify_directional_entry(self.initial,self.profile)
        self.assertTrue(result['passed'])
        self.assertFalse(result['rigid_transfer_qualified'])
        for bins in (-2,2):
            value=copy.deepcopy(self.initial)
            value['snapshot']['8081']['state']['native_position']+=bins*25/65535
            self.assertTrue(task.verify_directional_entry(value,self.profile)['passed'])

    def test_changed_individual_pose_or_sum_rejected(self):
        for offsets in [(3,0),(0,-3),(2,2),(-2,-2)]:
            value=copy.deepcopy(self.initial)
            for port,bins in zip(('8081','8088'),offsets):
                value['snapshot'][port]['state']['native_position']+=bins*25/65535
            with self.assertRaises(ValueError):task.verify_directional_entry(value,self.profile)

    def test_stale_enabled_and_nonfinite_observations_rejected(self):
        for key,value in [('phase',1),('target_active',True),('active_source','other'),
                          ('native_position',float('nan')),('feedback_fresh',False),('feedback_age',.020)]:
            initial=copy.deepcopy(self.initial);initial['snapshot']['8081']['state'][key]=value
            with self.assertRaises(ValueError):task.verify_directional_entry(initial,self.profile)
        initial=copy.deepcopy(self.initial);initial['checked_at']+=.025
        with self.assertRaises(ValueError):task.verify_directional_entry(initial,self.profile)

    def test_missing_and_mutated_directional_evidence_rejected(self):
        with self.assertRaises(ValueError):task.verify_directional_entry(self.initial,dict(self.profile,provenance={}))
        with tempfile.TemporaryDirectory()as d:
            p=Path(d)/'reference.json';value=runtime.read(self.reference);value['evidence'].pop('physical')
            p.write_text(json.dumps(value))
            profile=dict(self.profile,provenance=dict(directional_reference=reference(p)))
            with self.assertRaisesRegex(ValueError,'pinned original'):task.verify_directional_entry(self.initial,profile)
            value=runtime.read(self.reference);value['evidence']['physical']['sha256']='0'*64;p.write_text(json.dumps(value))
            profile=dict(self.profile,provenance=dict(directional_reference=reference(p)))
            with self.assertRaisesRegex(ValueError,'changed'):task.verify_directional_entry(self.initial,profile)

    def test_actual_entry_dispatch_keeps_directional_gate(self):
        initial=copy.deepcopy(self.initial)
        initial['snapshot']['8082']['state']['position']=-328.99126610741183-.024
        with tempfile.TemporaryDirectory()as d:
            p=Path(d)/'after.json';p.write_text(json.dumps(initial))
            config=dict(role='active',profile=self.profile,entry_result=dict(after=reference(p)))
            with patch.object(task,'configuration',return_value=config),patch.object(task.importlib,'import_module')as geometry:
                with patch.object(task,'verify_paired_baseline',side_effect=AssertionError('Wrong entry policy')):
                    self.assertTrue(task.verify_entry(initial))
                    geometry.return_value.entry.assert_called_once()
                    config['profile']=dict(self.profile,provenance={})
                    with self.assertRaisesRegex(ValueError,'qualified directional'):task.verify_entry(initial)


if __name__=='__main__':unittest.main()
