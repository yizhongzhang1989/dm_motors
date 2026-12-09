"""Harmless-child and software-fixture checks; never call a motor program."""
import copy
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from run_unloaded_lifecycle import observe,run,terminal_proof
from unloaded_runtime_context import read

ROOT=Path(os.environ['UNLOADED_LIFECYCLE_TEST_ROOT'])


class OwnerTests(unittest.TestCase):
    def test_all_software_preparations_refuse_execution(self):
        for role in('active','passive'):
            for purpose in('startup','restoration'):
                with self.subTest(role=role,purpose=purpose):
                    p=ROOT/('lifecycle-'+role+'-'+purpose+'-fixture002')
                    with self.assertRaisesRegex(ValueError,'Software preparation cannot execute'):
                        run(reference(p/'PREPARATION.json'))
                    self.assertFalse((p/'OWNER-INTENT.json').exists())

    def test_observation_timeout_keeps_original_child_until_exit(self):
        with tempfile.TemporaryDirectory(prefix='unloaded-owner-harmless-')as directory:
            root=Path(directory)
            command=['/usr/bin/python3','-c','import time; time.sleep(15.2); print("same-child-finished")']
            receipt=observe(command,dict(os.environ),root,'harmless',.1)
            spawn=read(reference(root/'harmless-SPAWN.json'))
            timeout=read(reference(root/'harmless-OBSERVATION-TIMEOUT.json'))
            self.assertEqual(receipt['returncode'],0)
            self.assertEqual(receipt['child_identity'],spawn['identity'])
            self.assertEqual(timeout['identity'],spawn['identity'])
            self.assertTrue(timeout['no_restart']and timeout['child_still_live'])
            self.assertTrue(receipt['child_exit_confirmed']and receipt['timeout'])
            self.assertEqual(Path(receipt['stdout']['path']).read_text(),'same-child-finished\n')
            self.assertFalse(Path('/proc',str(receipt['child_pid'])).exists())

    def test_terminal_binding_and_live_process_rejection(self):
        preparation=read(reference(ROOT/'lifecycle-passive-restoration-fixture002/PREPARATION.json'))
        config=read(preparation['configuration'])
        with tempfile.TemporaryDirectory(prefix='unloaded-terminal-fixture-')as directory:
            root=Path(directory)
            nonexistent=dict(pid=1_000_000_000,start_ticks='1',exited=True)
            parent=put(root/'parent.json',nonexistent)
            stop=put(root/'stop.json',dict(passed=True))
            result=put(root/'result.json',dict(parent_exited=True,runtime_profile=config['runtime_profile'],
                owned=[nonexistent],parent_spawn=parent,outer_stop=stop))
            proof=dict(runtime_profile=config['runtime_profile'],current_binding=config['current_binding'],
                parent_exited=True,owned=[nonexistent],result=result,outer_stop=stop,parent_spawn=parent,
                parent_config=reference(ROOT/'software-fixture-passive005/PARENT-CONFIG.json'))
            ref=put(root/'terminal.json',proof)
            self.assertEqual(terminal_proof(ref,config),proof)
            bad=copy.deepcopy(proof);bad['runtime_profile']=reference(ROOT/'INITIAL.json')
            with self.assertRaisesRegex(ValueError,'Exact stopped and reaped'):
                terminal_proof(put(root/'wrong-profile.json',bad),config)
            fields=Path('/proc',str(os.getpid()),'stat').read_text().rsplit(') ',1)[1].split()
            bad=copy.deepcopy(proof);bad['owned']=[dict(pid=os.getpid(),start_ticks=fields[19])]
            with self.assertRaisesRegex(ValueError,'remains live'):
                terminal_proof(put(root/'live-process.json',bad),config)
            bad=copy.deepcopy(proof);bad['outer_stop']=put(root/'wrong-stop.json',dict(passed=True))
            with self.assertRaisesRegex(ValueError,'Actual task exit'):
                terminal_proof(put(root/'mixed-stop.json',bad),config)

    def test_exact_active_controller_retirement(self):
        prepared=read(reference(ROOT/'lifecycle-active-restoration-fixture002/PREPARATION.json'))
        config=read(prepared['configuration'])
        with tempfile.TemporaryDirectory(prefix='unloaded-active-terminal-')as directory:
            root=Path(directory);parent_identity=dict(pid=1_000_000_999,start_ticks='1',exited=True)
            parent=put(root/'parent.json',parent_identity);stop=put(root/'stop.json',dict(passed=True))
            parent_config=reference(ROOT/'software-fixture-baseline003/PARENT-CONFIG.json')
            controller=read(read(parent_config)['physical_launch'])['processes']['controller']
            retired=put(root/'retired.json',dict(identity=controller,exited=True))
            result=put(root/'result.json',dict(parent_exited=True,runtime_profile=config['runtime_profile'],
                owned=[parent_identity],parent_spawn=parent,outer_stop=stop))
            proof=dict(runtime_profile=config['runtime_profile'],current_binding=config['current_binding'],
                parent_exited=True,owned=[parent_identity],result=result,outer_stop=stop,parent_spawn=parent,
                parent_config=parent_config,controller_retired=retired)
            self.assertEqual(terminal_proof(put(root/'terminal.json',proof),config),proof)
            wrong=copy.deepcopy(controller);wrong['pid']+=123
            proof['controller_retired']=put(root/'wrong-retired.json',dict(identity=wrong,exited=True))
            with self.assertRaisesRegex(ValueError,'Exact research controller'):
                terminal_proof(put(root/'wrong-controller.json',proof),config)


if __name__=='__main__':unittest.main()
