"""Subprocess tests of single-use execution, failure recovery and live observation.
All child programs and the live controller are temporary stand-ins; no ROS/CAN.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest
import qualified_cycle as q

PYTHON = '/usr/bin/python3'
COMMON = '''import json,os,signal,subprocess,sys,time
from pathlib import Path
P=Path(__file__).resolve().parent
w=json.loads((P/'world.json').read_text());a=w['artifacts'];scenario=w['scenario']
def save(p,x):Path(p).write_text(json.dumps(x))
def ident(pid):
 s=Path('/proc',str(pid),'stat').read_text().rsplit(') ',1)[1].split();return dict(pid=pid,start_ticks=s[19],state=s[0])
def call(role):
 with(P/'calls.jsonl').open('a')as f:f.write(json.dumps(dict(role=role,pid=os.getpid()))+'\\n')
'''
PARENT = COMMON + '''call('parent');stopped=[False]
signal.signal(signal.SIGINT,lambda *_:stopped.__setitem__(0,True))
end=time.monotonic()+w.get('root_delay',.04)
while time.monotonic()<end and not stopped[0]:time.sleep(.005)
raise SystemExit(1 if stopped[0]or scenario=='fault' else 0)
'''
ROOT = COMMON + '''call('root')
p=subprocess.Popen(['/usr/bin/python3','-B',str(P/'parent.py'),'--config',str(P/'parent-config.json'),'--execute'])
save(a['trial_intent'],dict(at=time.monotonic()))
save(a['parent_spawn'],ident(p.pid));rc=p.wait()
c=json.loads((P/'controller-spawn.json').read_text())['identity']
if scenario!='live_controller':
 os.kill(c['pid'],signal.SIGTERM)
 end=time.monotonic()+1
 while time.monotonic()<end:
  try:
   if ident(c['pid'])['state']=='Z':break
  except FileNotFoundError:break
  time.sleep(.005)
save(a['controller_retired'],dict(identity=c,exited=True))
if scenario!='missing_stop':save(a['outer_stop'],dict(passed=True))
if scenario!='missing_root':save(a['root_result'],dict(parent_returncode=rc,parent_exited=True,parent_timed_out=False,forced=[],problem=None,owned=[],execution_complete=rc==0))
if scenario=='malformed_protocol':Path(a['protocol_result']).write_text('broken json')
elif scenario!='missing_protocol':save(a['protocol_result'],dict(execution_complete=rc==0,parent_stop_confirmed=True,cleanup_errors=[],failure=None if rc==0 else 'guard'))
raise SystemExit(rc)
'''
TRANSITION = COMMON + '''call('transition');time.sleep(w.get('transition_delay',.01))
if scenario=='restore_failure':raise SystemExit(1)
save(a['restore_result'],dict(success=scenario!='rollback',recovered=scenario=='rollback'))
'''
FINALIZER = COMMON + '''call('finalizer')
r=json.loads(Path(a['restore_receipt']).read_text());assert r['returncode']==0 and r['child_exit_confirmed'] and not Path('/proc',str(r['child_pid'])).exists()
if scenario=='finalizer_failure':raise SystemExit(1)
save(a['restored_binding'],dict(completed=True,no_enable_requested=True,motion_admitted=False,epoch=12))
'''


class Fixture:
    def __init__(self, scenario='normal', root_delay=.04, transition_delay=.01, observation=2.):
        self.temp = tempfile.TemporaryDirectory()
        self.path = p = Path(self.temp.name)
        self.controller = None
        def put(name, value):
            target = p / name; target.write_text(json.dumps(value)); return target
        for name, code in [('parent.py', PARENT), ('root.py', ROOT), ('transition.py', TRANSITION), ('finalizer.py', FINALIZER)]:
            (p / name).write_text(code)
        (p / 'controller.py').write_text('import time\ntime.sleep(60)\n')
        command = [PYTHON, '-B', str(p / 'controller.py')]
        self.controller = subprocess.Popen(command)
        ident = dict(q.identity(self.controller.pid), args=command,
                     program=str(Path(PYTHON).resolve()), program_sha256=q.reference(PYTHON)['sha256'])
        put('controller-spawn.json', {'identity': ident})
        core = put('core.json', dict(epoch=11))
        (p / 'wrapper.py').write_text("import json\nfrom pathlib import Path\nD=json.loads(Path("+repr(str(core))+").read_text())\ndef fresh():\n return {'snapshot':{p:{'state':dict(phase=0,status=0,target_active=False,active_source='',feedback_fresh=True,absolute_position_valid=True,feedback_age=.001)} for p in ('8081','8082','8088')}}\n")
        env = put('env.json', dict(os.environ))
        budget = put('budget.json', dict(hypothesis_deadline=time.monotonic()+600))
        config = put('parent-config.json', dict(runner_source=q.reference(p / 'parent.py')))
        manifest = put('manifest.json', dict(current=True))
        plan = put('recovery-plan.json', dict(current_binding=q.reference(core),task_plan=q.reference(config)))
        bindings = put('recovery-bindings.json', dict(plan=q.reference(plan),current_wrapper=q.reference(p/'wrapper.py'),
                        helper_environment=q.reference(env),current_manifest=q.reference(manifest),source_pins=[]))
        checks = put('recovery-checks.json',dict(passed=True,plan=q.reference(plan),bindings=q.reference(bindings),transition_source=q.reference(p/'transition.py')))
        admission = put('admission.json',dict(passed=True,maximum_contact_invocations=1,automatic_retry=False,
                                             parent=q.reference(config),recovery=q.reference(checks),ingress_files=[q.reference(p/name) for name in ('parent.py','root.py','transition.py','finalizer.py')]))
        self.artifacts = artifacts = {k:str(p/(k+'.json')) for k in q.ARTIFACT_NAMES}
        put('world.json',dict(artifacts=artifacts,scenario=scenario,root_delay=root_delay,transition_delay=transition_delay))
        pins = dict(admission=admission,parent_config=config,parent_program=p/'parent.py',core_binding=core,
                    wrapper=p/'wrapper.py',environment=env,controller_spawn=p/'controller-spawn.json',budget=budget,
                    root_program=p/'root.py',transition_program=p/'transition.py',finalizer_program=p/'finalizer.py',
                    recovery_plan=plan,recovery_checks=checks,recovery_bindings=bindings,recovery_environment=env)
        spec = put('spec.json',dict(trial='isolated',run_directory=str(p/'run'),pins={k:str(v)for k,v in pins.items()},
                    artifacts=artifacts,observation_seconds=dict(root=observation,transition=observation,finalizer=observation)))
        self.bundle = p/'bundle.json'
        q.bind(spec,self.bundle)

    def cli(self, action):
        return subprocess.run([PYTHON,'-B',str(q.SELF),action,str(self.bundle)],capture_output=True,text=True,timeout=12)

    def finish(self, first):
        r=first;end=time.monotonic()+8
        while r.returncode==3 and time.monotonic()<end:
            time.sleep(.06);r=self.cli('observe')
        return r

    def calls(self):
        p=self.path/'calls.jsonl'
        return [json.loads(v)['role']for v in p.read_text().splitlines()]if p.exists()else[]

    def close(self):
        # Do not leave fake children behind even if a test assertion fails.
        for role in q.ROLES:
            p=self.path/'run'/f'{role}-LAUNCH.json'
            if p.exists():
                ident=q.read(p)['identity']
                if q.alive(ident):os.kill(ident['pid'],signal.SIGTERM)
        if self.controller is not None:
            if self.controller.poll()is None:self.controller.terminate()
            self.controller.wait(timeout=2)
        time.sleep(.05)
        self.temp.cleanup()


class LifecycleTests(unittest.TestCase):
    def fixture(self, *args, **kwargs):
        f=Fixture(*args,**kwargs);self.addCleanup(f.close);return f

    def result(self, f, expected):
        r=f.finish(f.cli('execute'));self.assertEqual(r.returncode,expected,(r.stdout,r.stderr))
        return json.loads(r.stdout)

    def test_normal_is_not_a_performance_pass_and_cannot_repeat(self):
        f=self.fixture();r=self.result(f,0)
        self.assertTrue(r['normal_protocol_passed']);self.assertTrue(r['intended_restoration_passed'])
        self.assertFalse(r['performance_assessed']);self.assertFalse(r['full_usability_qualified'])
        self.assertEqual(f.calls(),['root','parent','transition','finalizer'])
        self.assertEqual(f.cli('execute').returncode,2)
        self.assertEqual(f.cli('observe').returncode,0)
        self.assertEqual(len(f.calls()),4)

    def test_guard_fault_restores_but_stays_failed(self):
        f=self.fixture('fault');r=self.result(f,1)
        self.assertEqual(r['root_returncode'],1);self.assertFalse(r['normal_protocol_passed'])
        self.assertTrue(r['intended_restoration_passed']);self.assertFalse(r['lifecycle_passed'])
        self.assertEqual(f.calls().count('transition'),1)

    def test_missing_or_malformed_protocol_result_does_not_skip_guarded_recovery(self):
        for case in ('missing_protocol','malformed_protocol'):
            with self.subTest(case=case):
                f=self.fixture(case);r=self.result(f,1)
                self.assertTrue(r['intended_restoration_passed']);self.assertFalse(r['normal_protocol_passed'])

    def test_missing_stop_root_or_live_controller_refuses_restoration(self):
        for case in ('missing_stop','missing_root','live_controller'):
            with self.subTest(case=case):
                f=self.fixture(case);r=self.result(f,1)
                self.assertFalse(r['intended_restoration_passed']);self.assertNotIn('transition',f.calls())
                self.assertIsNotNone(r['error'])

    def test_restore_failure_and_rollback_are_not_normal_success(self):
        for case in ('restore_failure','finalizer_failure','rollback'):
            with self.subTest(case=case):
                f=self.fixture(case);r=self.result(f,1)
                self.assertFalse(r['intended_restoration_passed']);self.assertFalse(r['lifecycle_passed'])
                if case=='rollback':self.assertTrue(r['rollback_completed'])
                if case=='restore_failure':self.assertNotIn('finalizer',f.calls())

    def test_live_timeout_observes_same_root_and_recovery_only_once(self):
        f=self.fixture(root_delay=.35,transition_delay=.2,observation=.05)
        r=f.cli('execute');self.assertEqual(r.returncode,3,(r.stdout,r.stderr))
        state=json.loads(f.cli('status').stdout);self.assertTrue(state['roles']['root']['child_live']or state['roles']['root']['worker_live'])
        self.assertEqual(f.cli('execute').returncode,2)
        r=f.finish(r);self.assertEqual(r.returncode,0,(r.stdout,r.stderr))
        self.assertEqual(f.calls(),['root','parent','transition','finalizer'])
        self.assertGreater(len(list((f.path/'run').glob('*-WAIT-*.json'))),0)

    def test_stop_uses_parent_handler_and_does_not_interrupt_recovery(self):
        f=self.fixture(root_delay=2.,observation=.05)
        r=f.cli('execute');self.assertEqual(r.returncode,3,(r.stdout,r.stderr))
        self.assertEqual(f.cli('stop').returncode,0)
        r=f.finish(r);self.assertEqual(r.returncode,1,(r.stdout,r.stderr))
        result=json.loads(r.stdout);self.assertTrue(result['outer_stop_passed']);self.assertTrue(result['intended_restoration_passed'])
        self.assertTrue((f.path/'run/STOP-DELIVERY.json').exists())
        self.assertEqual(f.calls(),['root','parent','transition','finalizer'])

    def test_stale_changed_and_consumed_bundles_never_launch(self):
        for case in ('expired','changed','consumed','archive','boot'):
            with self.subTest(case=case):
                f=self.fixture()
                if case=='changed':(f.path/'root.py').write_text('# altered\n')
                elif case=='consumed':Path(f.artifacts['trial_intent']).write_text('{}')
                else:
                    b=q.read(f.bundle)
                    if case=='archive':b['execution_authorized']=False
                    elif case=='boot':b['boot_id']='another-boot'
                    else:
                        (f.path/'budget.json').write_text(json.dumps(dict(hypothesis_deadline=time.monotonic()-1)))
                        b['pins']['budget']=q.reference(f.path/'budget.json')
                    f.bundle.write_text(json.dumps(b))
                self.assertEqual(f.cli('execute').returncode,2)
                self.assertEqual(f.calls(),[])

    def test_observer_death_does_not_restart_the_owned_trial(self):
        f=self.fixture(root_delay=.6,observation=2.)
        observer=subprocess.Popen([PYTHON,'-B',str(q.SELF),'execute',str(f.bundle)],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        until=time.monotonic()+3
        while not(f.path/'run/root-LAUNCH.json').exists()and time.monotonic()<until:time.sleep(.01)
        self.assertTrue((f.path/'run/root-LAUNCH.json').exists())
        observer.kill();observer.communicate(timeout=2)
        r=f.finish(f.cli('observe'));self.assertEqual(r.returncode,0,(r.stdout,r.stderr))
        self.assertEqual(f.calls(),['root','parent','transition','finalizer'])

    def test_interrupt_requests_original_parent_stop_and_waits_for_recovery(self):
        f=self.fixture(root_delay=2.,observation=3.)
        observer=subprocess.Popen([PYTHON,'-B',str(q.SELF),'execute',str(f.bundle)],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        until=time.monotonic()+3
        while not Path(f.artifacts['parent_spawn']).exists()and time.monotonic()<until:time.sleep(.01)
        self.assertTrue(Path(f.artifacts['parent_spawn']).exists());observer.send_signal(signal.SIGINT)
        out,err=observer.communicate(timeout=6);self.assertEqual(observer.returncode,1,(out,err))
        result=json.loads(out);self.assertTrue(result['outer_stop_passed']);self.assertTrue(result['intended_restoration_passed'])
        self.assertTrue(q.read(f.path/'run/STOP-DELIVERY.json')['sent'])
        self.assertEqual(f.calls(),['root','parent','transition','finalizer'])

    def test_duplicate_internal_worker_cannot_launch_a_second_root(self):
        f=self.fixture(root_delay=.3,observation=.05)
        r=f.cli('execute');self.assertEqual(r.returncode,3,(r.stdout,r.stderr))
        duplicate=subprocess.run([PYTHON,'-B',str(q.SELF),'_child',str(f.bundle),'root'],capture_output=True,text=True,timeout=2)
        self.assertEqual(duplicate.returncode,2)
        result=f.finish(r);self.assertEqual(result.returncode,0,(result.stdout,result.stderr))
        self.assertEqual(f.calls().count('root'),1)

    def test_observe_never_starts_an_unclaimed_bundle(self):
        f=self.fixture();self.assertEqual(f.cli('observe').returncode,2);self.assertEqual(f.calls(),[])


if __name__=='__main__':unittest.main()
