"""Final data ordering and environment-cycle checks, without task execution.

Hardware-facing final entry validation is represented by an explicit fixture
receipt. The passive binder's successful preflight branch is simulated only
in memory; actual software recovery checks remain false and the generated
entry programs still refuse execution before ROS. No performance is claimed.
"""
import copy
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
from unittest.mock import patch

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read
from prepare_unloaded_task import prepare_base,bind_timing,finalize
from prepare_unloaded_lifecycle import prepare as prepare_recovery
import bind_unloaded_passive as passive

ROOT=Path(os.environ['UNLOADED_LIFECYCLE_TEST_ROOT'])
TOOLS=Path(__file__).parent


class FinalizationTests(unittest.TestCase):
    def base(self,root,role):
        fixture=read(reference(ROOT/('task-owner-'+role+'-fixture005/FIXTURE.json')))
        old=read(read(fixture['base'])['configuration'])
        base=read(prepare_base(task=root/'task',output=root/'capture',profile_ref=old['runtime_profile'],
            current_wrapper=old['current_wrapper'],current_binding=old['current_binding'],
            execution_contract=old['execution_contract'],owner_bundle=old['owner_bundle'],runtime_build=old['runtime_build'],
            base_environment=old['base_environment'],entry_reference=old['entry_reference'],workspace=old['workspace'],
            trial_id='SOFTWARE_FINAL_SEQUENCE_'+role,launch_pins=old.get('launch_pins')))
        return fixture,old,base,Path(read(base['configuration'])['task_directory'])

    def consume(self,base,execution):
        ref=read(execution)['execution']
        code="import sys;sys.path.insert(0,"+repr(str(TOOLS))+ ");import unloaded_task_context as c;c.execution();\ntry:c.admit('trial')\nexcept ValueError as e:\n assert 'Software task has no hardware admission' in str(e)\nelse:raise AssertionError('Software task admitted')\nprint('exact-final-binding-and-software-guard')"
        result=subprocess.run(['/usr/bin/python3','-B','-c',code,'--execution',ref['path'],'--execution-sha256',ref['sha256']],
            env=read(base['environment']),capture_output=True,text=True,timeout=10)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(result.stdout.strip(),'exact-final-binding-and-software-guard')

    def test_active_final_data_and_exact_environment(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);fixture,old,base,task=self.base(root,'active')
            old_task=Path(old['task_directory'])
            parent=put(task/'PARENT-CONFIG.json',read(reference(old_task/'PARENT-CONFIG.json')))
            put(task/'CONTROLLER-SPAWN003.json',read(reference(old_task/'CONTROLLER-SPAWN003.json')))
            timing=read(reference(old_task/'THREAD-TIMING-BINDING.json'))
            bind_timing(base['configuration'],timing['observer'],timing['qualification'])
            validation=put(task/'SYNTHETIC-ENTRY-VALIDATION.json',dict(passed=True,software_fixture=True,
                parent_config=parent,task_configuration=base['configuration']))
            prior=read(fixture['execution'])
            measurement=put(task/'PROSPECTIVE-MEASUREMENT.json',dict(at=time.monotonic(),software_fixture=True))
            execution=finalize(task_ref=base['configuration'],recovery_preparation=prior['recovery_preparation'],
                recovery_checks=prior['recovery_checks'],physical_invocation=1_000_001,validation=validation,
                ingress_files=[measurement])
            from prospective_measurement_binding import require_predeclared
            admission=read(reference(task/'ROOT-ADMISSION001.json'))
            self.assertTrue(require_predeclared([(measurement,read(measurement))],admission,time.monotonic()))
            self.assertFalse(read(prior['recovery_checks'])['passed'])
            self.consume(base,execution)

    def test_passive_spec_environment_recovery_and_finalization_have_no_hash_cycle(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);fixture,old,base,task=self.base(root,'passive')
            selected=ROOT/'software-fixture-passive005'
            template=read(reference(selected/'TASK-SPEC.json'))
            snapshot=dict(states={a:dict(v,position=template['origins'][a])for a,v in template['identities'].items()},
                bus=dict(epoch=template['bus_identity']['epoch'],observer_dropped=template['bus_identity']['observer_dropped'],
                    client_names=[v['name']for v in template['bus_identity']['clients']],
                    client_tokens=[v['token']for v in template['bus_identity']['clients']]),
                controllers=dict(legacy=template['legacy_witness']))
            spec=passive.specification(task=task,runtime=ROOT/'runtime/passive',profile_ref=old['runtime_profile'],
                template=reference(selected/'TASK-SPEC.json'),snapshot_ref=put(task/'SYNTHETIC-SNAPSHOT.json',snapshot),
                source_environment=base['environment'],native_entry=template['native_entry'],output=root/'capture',
                session='software_final_sequence_passive',origin_positions=template['origins'])
            previous=read(read(fixture['execution'])['recovery_preparation'])
            old_config=read(previous['configuration'])
            recovery=prepare_recovery(output=root/'recovery',purpose='restoration',profile_ref=old['runtime_profile'],
                task_plan=spec,execution_contract=old_config['execution_contract'],lifecycle_bundle=old_config['lifecycle_bundle'],
                runtime=ROOT/'runtime/passive',workspace=old['workspace'],current_wrapper=old['current_wrapper'],
                current_binding=old['current_binding'],fresh=fixture['initial'],base_environment=read(base['environment']),
                binding_template=previous['bindings'])
            recovery_ref=put(root/'recovery/PREPARATION.json',recovery)
            code="import sys;sys.path.insert(0,"+repr(str(TOOLS))+");from preflight_unloaded_lifecycle import inspect,seal;from prepare_unloaded_profile import put;from build_unloaded_runtime import reference;p=reference(sys.argv[1]);r=inspect(p,allow_software_fixture=True);ref=put(sys.argv[2],r);seal(p,ref);print(r['statements'])"
            result=subprocess.run(['/usr/bin/python3','-B','-c',code,recovery_ref['path'],str(root/'recovery/PREIO-REVIEW.json')],
                env=read(recovery['environment']),capture_output=True,text=True,timeout=20)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertEqual(result.stdout.strip(),'23')
            checks=reference(root/'recovery/transition/EXECUTION-CHECKS001.json')
            self.assertFalse(read(checks)['passed'])
            self.assertEqual(read(recovery['plan'])['task_plan'],spec)
            review=read(reference(selected/'EXECUTION-REVIEW.json'))
            kwargs=dict(task=task,spec_ref=spec,recovery_checks=checks,compatibility=review['compatibility'],
                qualifications={k:review[k]for k in('normal_qualification','fault_qualification','window_qualification')},
                current={k:review[k]for k in('current_wrapper','current_binding','manifest','core')},
                root_scripts=list(review['root_scripts'].values()),actual_owner=review['actual_owner'],
                preparation_deadline=review['preparation_deadline'],source_plan_preflight=review['source_plan_preflight'])
            with self.assertRaisesRegex(ValueError,'Normal recovery is not prepared'):
                passive.finalize(**kwargs)
            # Simulate this one successful hardware-preparation branch without
            # changing the actual false check file or executing any owner.
            original_read=passive.read
            def preview(ref):
                value=original_read(ref)
                return dict(value,passed=True)if ref==checks else value
            with patch.object(passive,'read',preview):parent=passive.finalize(**kwargs)
            self.assertFalse(read(checks)['passed'])
            self.assertEqual(read(read(parent)['execution_review'])['recovery_checks'],checks)
            validation=put(task/'SYNTHETIC-ENTRY-VALIDATION.json',dict(passed=True,software_fixture=True,
                task_configuration=base['configuration'],parent_config=parent))
            execution=finalize(task_ref=base['configuration'],recovery_preparation=recovery_ref,recovery_checks=checks,
                physical_invocation=1_000_002,validation=validation)
            self.consume(base,execution)


if __name__=='__main__':unittest.main()
