"""Synthetic terminal handoff tests; no ROS, motor or child process launches."""
import copy
import os
from pathlib import Path
import tempfile
import unittest

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read
from unloaded_task_context import environment_recipe
from run_unloaded_task import seal
from run_unloaded_lifecycle import terminal_proof

ROOT=Path(os.environ['UNLOADED_LIFECYCLE_TEST_ROOT'])


def fixture(root,role,started=True,stop_passed=True):
    old=ROOT/('task-owner-'+role+'-fixture005/task')
    c=read(reference(old/'TASK-CONFIG.json'));c['task_directory']=str(root)
    task=put(root/'TASK-CONFIG.json',c)
    environment=put(root/'environment.json',environment_recipe(read(c['base_environment']),c['runtime_profile'],task,c.get('launch_pins')))
    parent_data=read(reference(old/'PARENT-CONFIG.json'))
    parent_config=put(root/'PARENT-CONFIG.json',parent_data)
    old_execution=read(reference(old/'EXECUTION.json'))
    execution=put(root/'EXECUTION.json',dict(old_execution,task_configuration=task,parent_config=parent_config))
    stop=put(root/'OUTER-STOP001.json',dict(passed=stop_passed,software_fixture=True))
    phantom=dict(pid=1_000_000_789,start_ticks='1',exited=True)
    parent=put(root/'PARENT-SPAWN.json',phantom)if started else None
    result=put(root/'ROOT-TRIAL-RESULT.json',dict(parent_started=started,parent_exited=True,
        parent_returncode=0 if started else None,parent_spawn=parent,owned=[phantom]if started else [],
        outer_stop=stop,task_configuration=task,runtime_profile=c['runtime_profile'],
        current_binding=c['current_binding'],problem=None if started else 'Synthetic pre-parent failure'))
    if role=='active':
        controller=read(parent_data['physical_launch'])['processes']['controller']
        put(root/'CONTROLLER-RETIRED.json',dict(identity=controller,exited=True))
    program=reference(Path(c['owner_bundle']['path']).parent/('run_'+role+'.py'))
    owner=put(root/'TRIAL-OWNER-RUN.json',dict(task_configuration=task,program=program,
        environment=environment,child_exit_confirmed=True,child_identity=dict(pid=1_000_000_790,start_ticks='1'),
        command=['/usr/bin/python3','-B',program['path'],'--execution',execution['path'],'--execution-sha256',execution['sha256']],
        returncode=0 if started else 1))
    recovery=read(read(old_execution['recovery_preparation'])['configuration'])
    return task,owner,execution,recovery


class TaskOwnerTests(unittest.TestCase):
    def test_exact_normal_and_preparent_stop_handoff(self):
        for role in('active','passive'):
            for started in(True,False):
                with self.subTest(role=role,parent_started=started),tempfile.TemporaryDirectory()as d:
                    root=Path(d);task,owner,execution,recovery=fixture(root,role,started)
                    proof=seal(task,owner,execution)
                    validated=terminal_proof(proof,recovery)
                    self.assertEqual(validated['parent_started'],started)
                    self.assertEqual(validated['owned'],read(validated['result'])['owned'])

    def test_failed_stop_never_hands_off(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);task,owner,execution,recovery=fixture(root,'passive',False,False)
            with self.assertRaisesRegex(ValueError,'Actual task exit'):
                seal(task,owner,execution)
            self.assertFalse((root/'TERMINAL.json').exists())

    def test_live_outer_owner_and_altered_program_rejected(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);task,owner,execution,recovery=fixture(root,'active')
            proof=read(seal(task,owner,execution))
            value=read(owner)
            fields=Path('/proc',str(os.getpid()),'stat').read_text().rsplit(') ',1)[1].split()
            value['child_identity']=dict(pid=os.getpid(),start_ticks=fields[19])
            bad=copy.deepcopy(proof);bad['owner_run']=put(root/'LIVE-OWNER.json',value)
            with self.assertRaisesRegex(ValueError,'outer task owner'):
                terminal_proof(put(root/'LIVE-TERMINAL.json',bad),recovery)
            value=read(owner);value['program']=dict(value['program'],sha256='0'*64)
            bad=copy.deepcopy(proof);bad['owner_run']=put(root/'WRONG-PROGRAM.json',value)
            with self.assertRaisesRegex(ValueError,'outer task owner'):
                terminal_proof(put(root/'WRONG-PROGRAM-TERMINAL.json',bad),recovery)

    def test_missing_parent_identity_cannot_claim_unstarted(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);task,owner,execution,recovery=fixture(root,'passive')
            proof=read(seal(task,owner,execution))
            proof['parent_spawn']=None
            with self.assertRaisesRegex(ValueError,'no witnessed identity'):
                terminal_proof(put(root/'MISSING-IDENTITY.json',proof),recovery)


if __name__=='__main__':unittest.main()
