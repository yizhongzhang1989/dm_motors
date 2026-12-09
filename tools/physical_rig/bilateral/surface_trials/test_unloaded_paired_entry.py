"""Admission regressions for a passive/active comparison; no motor I/O."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

from build_unloaded_runtime import reference
import unloaded_task_context as context

BIN=25/65535


class PairedEntryTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        self.baseline=dict(passed=True,baseline_eligible=True,profile_id=context.PROFILE_ID,
            pose_return=dict(passed=True,axes={str(a):dict(initial_native_median=q)
                for a,q in [(1,1.),(3,2.)]}))
        self.path=self.root/'baseline.json'
        self.path.write_text(json.dumps(self.baseline))
        self.profile=dict(profile_id=context.PROFILE_ID,provenance=dict(passive=reference(self.path)),
            anchor=round((2.+12.5)/BIN))
        self.initial=dict(snapshot={port:dict(state=dict(position=q,native_position=q,
            phase=0,status=0,target_active=False,active_source=''))
            for port,q in [('8081',1.),('8082',0.),('8088',2.)]})

    def test_exact_and_two_bin_boundary_pass_without_fitting(self):
        for error in [0.,-2*BIN,2*BIN]:
            value=copy.deepcopy(self.initial)
            value['snapshot']['8081']['state']['native_position']+=error
            result=context.verify_paired_baseline(value,self.profile)
            self.assertTrue(result['passed'])
            self.assertAlmostEqual(result['axes']['1']['error_rad'],error)
            self.assertEqual(result['axes']['1']['initial_native'],1.)

    def test_three_bin_drift_and_enabled_state_fail(self):
        for port in ['8081','8088']:
            for key,value in [('native_position',self.initial['snapshot'][port]['state']['native_position']+3*BIN),
                              ('phase',1),('status',1),('target_active',True),('active_source','unexpected')]:
                with self.subTest(port=port,key=key):
                    initial=copy.deepcopy(self.initial);initial['snapshot'][port]['state'][key]=value
                    with self.assertRaisesRegex(ValueError,'Actual disabled pose'):
                        context.verify_paired_baseline(initial,self.profile)

    def test_nonfinite_pose_fails(self):
        for value in [float('nan'),float('inf'),float('-inf')]:
            initial=copy.deepcopy(self.initial);initial['snapshot']['8081']['state']['native_position']=value
            with self.assertRaisesRegex(ValueError,'must be finite'):
                context.verify_paired_baseline(initial,self.profile)

    def test_missing_failed_or_different_profile_evidence_fails(self):
        with self.assertRaisesRegex(ValueError,'requires its qualified'):
            context.verify_paired_baseline(self.initial,dict(self.profile,provenance={}))
        for key,value in [('passed',False),('baseline_eligible',False),('profile_id','different')]:
            baseline=dict(self.baseline,**{key:value});self.path.write_text(json.dumps(baseline))
            profile=dict(self.profile,provenance=dict(passive=reference(self.path)))
            with self.assertRaisesRegex(ValueError,'unqualified or uses another'):
                context.verify_paired_baseline(self.initial,profile)

    def test_changed_evidence_hash_fails(self):
        self.path.write_text(json.dumps(dict(self.baseline,passed=False)))
        with self.assertRaises(ValueError):
            context.verify_paired_baseline(self.initial,self.profile)

    def test_existing_entry_path_rejects_accumulated_drift(self):
        # A is one bin from the latest entry but three from the passive origin.
        # The existing entry check alone would admit this accumulated change.
        initial=copy.deepcopy(self.initial);prior=copy.deepcopy(self.initial)
        for key in ['position','native_position']:
            initial['snapshot']['8081']['state'][key]+=3*BIN
            prior['snapshot']['8081']['state'][key]+=2*BIN
        after=self.root/'after.json';after.write_text(json.dumps(prior))
        config=dict(role='active',profile=self.profile,entry_result=dict(after=reference(after)))
        geometry=types.SimpleNamespace(entry=lambda positions:None)
        with patch.object(context,'configuration',return_value=config),patch.object(context.importlib,'import_module',return_value=geometry):
            with self.assertRaisesRegex(ValueError,'original paired passive baseline'):
                context.verify_entry(initial)
            config['role']='passive'
            self.assertTrue(context.verify_entry(initial))

    def test_existing_wrapper_loader_works_in_clean_interpreter(self):
        wrapper=self.root/'selected_wrapper.py';binding=self.root/'binding.json'
        binding.write_text('{}')
        (self.root/'wrapper_sibling.py').write_text('value = {}\n')
        wrapper.write_text('from wrapper_sibling import value\nD = value\ndef fresh():\n raise AssertionError("No live read in import test")\n')
        imports='import sys;sys.path.insert(0,'+repr(str(Path(context.__file__).parent))+');import unloaded_task_context as c;'
        config=dict(current_wrapper=reference(wrapper),current_binding=reference(binding))
        bad='import importlib.util;s=importlib.util.spec_from_file_location("selected",'+repr(str(wrapper))+');m=importlib.util.module_from_spec(s);s.loader.exec_module(m)'
        old=subprocess.run([sys.executable,'-I','-B','-c',bad],cwd='/',capture_output=True,text=True)
        self.assertNotEqual(old.returncode,0)
        self.assertIn("No module named 'wrapper_sibling'",old.stderr)
        good=imports+'c.configuration=lambda:'+repr(config)+';m=c.current_wrapper();assert m.D=={}'
        new=subprocess.run([sys.executable,'-I','-B','-c',good],cwd='/',capture_output=True,text=True)
        self.assertEqual(new.returncode,0,new.stderr)


if __name__=='__main__':unittest.main()
