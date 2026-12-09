"""Preparation cleanup guards and synthetic STOP handoff; no hardware I/O."""
import copy
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read
import unloaded_task_context as context
import unloaded_preparation_abort as abort
from run_unloaded_lifecycle import terminal_proof
from run_unloaded_preparation_abort import run

ROOT=Path(os.environ['UNLOADED_LIFECYCLE_TEST_ROOT'])


def fixture(root,role='active',spawned=True,stop_passed=True):
    base=ROOT/('task-owner-'+role+'-fixture005/task')
    c=read(reference(base/'TASK-CONFIG.json'));c['task_directory']=str(root)
    task=put(root/'TASK-CONFIG.json',c)
    env=put(root/'environment.json',context.environment_recipe(read(c['base_environment']),c['runtime_profile'],task,c.get('launch_pins')))
    previous=[]
    if role=='active':
        put(root/'IDLE-GUARD-INTENT.json',dict(software_fixture=True))
        program=reference(Path(c['owner_bundle']['path']).parent/'launch_idle.py')
        previous.append(put(root/'IDLE-OWNER-RUN.json',dict(task_configuration=task,program=program,
            environment=env,child_exit_confirmed=True,child_identity=dict(pid=1_000_000_201,start_ticks='1'))))
    identity=None
    if spawned:
        identity=dict(pid=1_000_000_202,start_ticks='1',program_sha256=read(c['runtime_profile'])['controller']['sha256'])
        put(root/'CONTROLLER-SPAWN003.json',dict(identity=identity))
    retired=put(root/'PREPARATION-CONTROLLER-RETIRED.json',dict(identity=identity,exited=True,no_owned_controller_spawn=not spawned))
    put(root/'ABORT-GUARD-INTENT.json',dict(task_configuration=task,preparation_owners=previous))
    stop=put(root/'PREPARATION-OUTER-STOP.json',dict(passed=stop_passed,software_fixture=True))
    result=put(root/'PREPARATION-ABORT-RESULT.json',dict(passed=stop_passed,preparation_aborted=True,
        task_configuration=task,runtime_profile=c['runtime_profile'],current_binding=c['current_binding'],
        preparation_owners=previous,outer_stop=stop,controller_retired=retired))
    program=reference(Path(c['owner_bundle']['path']).parent/'unloaded_preparation_abort.py')
    owner=put(root/'ABORT-OWNER-RUN.json',dict(child_exit_confirmed=True,child_identity=dict(pid=1_000_000_203,start_ticks='1'),
        returncode=0,task_configuration=task,program=program,environment=env,
        command=['/usr/bin/python3','-B',program['path']]))
    proof=dict(preparation_aborted=True,task_configuration=task,runtime_profile=c['runtime_profile'],
        current_binding=c['current_binding'],result=result,outer_stop=stop,owner_run=owner)
    config=dict(runtime_profile=c['runtime_profile'],current_binding=c['current_binding'])
    return proof,config


class PreparationAbortTests(unittest.TestCase):
    def test_exact_abort_handoff_with_and_without_idle_controller(self):
        for role,spawned in [('active',True),('active',False),('passive',False)]:
            with self.subTest(role=role,spawned=spawned),tempfile.TemporaryDirectory()as d:
                root=Path(d);proof,config=fixture(root,role,spawned)
                self.assertEqual(terminal_proof(put(root/'TERMINAL.json',proof),config),proof)
                self.assertFalse((root/'PARENT-CONFIG.json').exists())

    def test_failed_stop_and_started_trial_cannot_restore(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);proof,config=fixture(root,stop_passed=False)
            with self.assertRaisesRegex(ValueError,'independent STOP'):
                terminal_proof(put(root/'TERMINAL.json',proof),config)
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);proof,config=fixture(root)
            put(root/'PHYSICAL-INTENT.json',dict(software_fixture=True))
            with self.assertRaisesRegex(ValueError,'started trial'):
                terminal_proof(put(root/'TERMINAL.json',proof),config)

    def test_live_cleanup_owner_and_missing_launcher_receipt_rejected(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);proof,config=fixture(root)
            owner=read(proof['owner_run'])
            fields=Path('/proc',str(os.getpid()),'stat').read_text().rsplit(') ',1)[1].split()
            owner['child_identity']=dict(pid=os.getpid(),start_ticks=fields[19])
            bad=copy.deepcopy(proof);bad['owner_run']=put(root/'LIVE-OWNER.json',owner)
            with self.assertRaisesRegex(ValueError,'succeeded and exited'):
                terminal_proof(put(root/'LIVE-TERMINAL.json',bad),config)
            put(root/'TRIAL-GUARD-INTENT.json',dict(software_fixture=True))
            with self.assertRaises(FileNotFoundError):
                terminal_proof(put(root/'MISSING-OWNER-TERMINAL.json',proof),config)

    def test_expired_phase_can_only_admit_cleanup_then_blocks_trial(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);task=put(root/'TASK-CONFIG.json',dict(software_fixture=True))
            c=dict(task_directory=str(root),role='passive',hardware_admission=True,
                phase=dict(hardware_admission=True,phase_deadline=0,closed_marker=str(root/'closed')))
            with patch.object(context,'configuration',return_value=c),patch.object(context,'reference',return_value=task):
                # Only the local intent function is exercised; run() is never
                # called while the synthetic hardware flag is true.
                self.assertEqual(abort.admit(),[])
                self.assertTrue((root/'ABORT-GUARD-INTENT.json').exists())
                with self.assertRaisesRegex(ValueError,'Aborted preparation'):
                    context.admit('trial')

    def test_software_program_and_owner_refuse_before_ROS(self):
        for role in('active','passive'):
            with self.subTest(role=role):
                root=ROOT/('task-owner-'+role+'-fixture005');f=read(reference(root/'FIXTURE.json'))
                base=read(f['base']);c=read(base['configuration'])
                command=['/usr/bin/python3','-B',str(Path(c['owner_bundle']['path']).parent/'unloaded_preparation_abort.py')]
                result=subprocess.run(command,env=read(base['environment']),capture_output=True,text=True,timeout=10)
                self.assertNotEqual(result.returncode,0)
                self.assertIn('Software preparation abort cannot access the physical rig',result.stderr)
                execution=read(f['execution'])
                with self.assertRaisesRegex(ValueError,'Software preparation cannot execute cleanup'):
                    run(base['configuration'],execution['recovery_preparation'])
                self.assertFalse((Path(c['task_directory'])/'ABORT-GUARD-INTENT.json').exists())


if __name__=='__main__':unittest.main()
