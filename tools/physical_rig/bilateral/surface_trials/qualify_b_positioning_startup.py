"""Exercise retained B parent startup with real subprocesses and inert adapters.

Consumes prepare_base output without creating workflow/owner/monitor in the
fixture. The real source is never executed; an inert child deliberately exits
before READY. Observer/ROS are replaced explicitly, so this qualifies directory
and process startup/cleanup only, never motion, STOP evidence or ROS timing.
"""
import argparse
import ast
import hashlib
import importlib.util
import inspect
import json
import os
from pathlib import Path
import runpy
import signal
import subprocess
import sys
import time
import types


def reference(path):
    p = Path(path).resolve()
    return dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def checked(item):
    if reference(item['path']) != item:
        raise ValueError('Changed fixture input: ' + item['path'])
    return Path(item['path'])


def put(path, data):
    with Path(path).open('x') as out:
        json.dump(data, out, indent=2, allow_nan=False)
        out.write('\n')
    return reference(path)


def isolated_child(role, config_path, supervisor):
    """Run the untouched __main__ with isolated adapters installed at init."""
    if role == 'source_fixture':
        print(json.dumps(dict(type='ISOLATED_SOURCE_STARTED', at=time.monotonic())), flush=True)
        return
    c = json.loads(Path(config_path).read_text())
    if c['physical'] is not False or c['hardware_admission'] is not False:
        raise ValueError('Only explicit software fixture configuration is allowed')
    actual_popen = subprocess.Popen
    launched = []

    def deny_io(event, args):
        if event.startswith('socket.'):
            raise RuntimeError('Network is forbidden in the startup fixture')
        if event == 'open' and isinstance(args[0], (str, bytes)):
            p = os.fsdecode(args[0])
            if p.startswith('/dev/') and p != '/dev/null':
                raise RuntimeError('Device access is forbidden in the startup fixture')

    sys.addaudithook(deny_io)

    def spawn(command, **kwargs):
        if role != 'owner' or command[:2] != ['taskset', '-c']:
            raise RuntimeError('Unexpected fixture child launch')
        intended = command[3:]
        if intended[:4] == [sys.executable, '-B', supervisor, 'monitor']:
            if intended[4:] != [config_path] or 'monitor' in launched:
                raise RuntimeError('Unexpected monitor input')
            child_role = 'monitor'
        elif intended[0] == c['source_binary'] and 'source_fixture' not in launched:
            child_role = 'source_fixture'
        else:
            raise RuntimeError('Unexpected or repeated source launch')
        launched.append(child_role)
        actual = command[:3] + [sys.executable, '-B', str(Path(__file__).resolve()),
            '--isolated-child', child_role, '--config', config_path, '--supervisor', supervisor]
        p = actual_popen(actual, **kwargs)
        put(Path(c['output']).parent / (child_role + '-isolated-launch.json'),
            dict(intended=command, actual=actual, pid=p.pid, role=child_role))
        return p

    class InertObserver:
        def __init__(self, config, label):
            self.c, self.role = config, label
            self.phase = 'disabled'
            self.neutral = self.error = self.pre_enable_datagram = None
            self.validation_failure = self.capability_probe = None
            self.rows, self.targets, self.controls, self.states = [], [], [], {}
            self.gate_completed = False
            self.enable_gate, self.reply_observations = [], []
            self.hb = types.SimpleNamespace(report=lambda: {'isolated_fixture': True})
            put(Path(config['output']) / label / 'ISOLATED-OBSERVER-ENTERED.json',
                dict(role=label, at=time.monotonic(), hardware_io=False))

        def ready(self): return True
        def check(self): pass
        def pump(self): pass
        def close(self): pass
        def stop_proof(self, why): return None

    def initialize():
        namespace = sys._getframe(1).f_globals
        if namespace['__file__'] != supervisor:
            raise RuntimeError('Unexpected original entrypoint')
        namespace['Observer'] = InertObserver
        namespace['subprocess'] = types.SimpleNamespace(Popen=spawn, PIPE=subprocess.PIPE,
            TimeoutExpired=subprocess.TimeoutExpired)

    def forbidden(*args, **kwargs):
        raise RuntimeError('Actual ROS/message construction is forbidden in startup fixture')

    def module(name, **values):
        value = types.ModuleType(name)
        value.__dict__.update(values)
        sys.modules[name] = value
        return value

    module('rclpy', init=initialize, shutdown=lambda: None, create_node=forbidden, spin_once=forbidden)
    module('rclpy.qos', QoSProfile=forbidden, ReliabilityPolicy=types.SimpleNamespace(BEST_EFFORT=0))
    module('dm_motor_interfaces'); module('dm_motor_interfaces.msg',
        **{name: forbidden for name in ('MotorState','MotorRequest','MotorReply','MotorSetpoint')})
    module('can_bus'); module('can_bus.msg', Frame=forbidden, Status=forbidden)
    module('std_srvs'); module('std_srvs.srv', Trigger=forbidden)
    module('std_msgs'); module('std_msgs.msg', UInt64MultiArray=forbidden)
    sys.argv = [supervisor, role, config_path]
    runpy.run_path(supervisor, run_name='__main__')


def qualify(args):
    from prepare_b_positioning_task import prepare_base
    original_config = dict(path=str(Path(args.task_config).resolve()), sha256=args.task_config_sha256)
    c = json.loads(checked(original_config).read_text())
    output = Path(args.output).resolve()
    output.mkdir()
    supervisor_ref = c['supervisor_files']['supervised_private.py']
    supervisor = str(checked(supervisor_ref))
    kwargs = {key:c[key] for key in ('current_wrapper','current_binding','execution_contract',
        'owner_bundle','runtime_build','base_environment','workspace')}
    kwargs.update(profile_ref=c['runtime_profile'], hardware_admission=False)
    before_ref = reference(args.previous_preparer)
    spec = importlib.util.spec_from_file_location('previous_b_preparer', before_ref['path'])
    previous = importlib.util.module_from_spec(spec); spec.loader.exec_module(previous)
    previous.prepare_base(output=output/'previous-task', **kwargs)
    previous_workflow = output/'previous-task/workflow'
    tree = ast.parse(Path(supervisor).read_text())
    run = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'run')
    startup = ast.Module(body=run.body[:2], type_ignores=[])
    # Execute the original output assignment and mkdir, before Observer exists.
    if not (isinstance(run.body[0], ast.Assign) and isinstance(run.body[1], ast.Expr)
            and ast.unparse(run.body[1]) == 'out.mkdir()'):
        raise ValueError('Retained parent startup changed; review fixture scope')
    try:
        exec(compile(startup, supervisor, 'exec'), {'Path':Path, 'c':{'output':str(previous_workflow)}, 'role':'owner'})
    except FileNotFoundError as error:
        old_failure = dict(type=type(error).__name__, path=error.filename)
    else:
        raise AssertionError('Previous preparation did not reproduce missing parent')

    base = prepare_base(output=output/'prepared-task', **kwargs)
    prepared = json.loads(checked(base).read_text())
    wire = prepared['wire']
    workflow = Path(wire['output'])
    if not workflow.is_dir() or list(workflow.iterdir()):
        raise AssertionError('Real preparation must create the empty shared output parent')
    try:
        prepare_base(output=output/'prepared-task', **kwargs)
    except ValueError as error:
        duplicate_rejected = str(error) == 'One new B positioning task directory required'
    else:
        duplicate_rejected = False
    if not duplicate_rejected:
        raise AssertionError('Existing task directory must remain rejected')
    # Only backend/admission differ; the untouched prepared output path is used.
    isolated = dict(wire, physical=False, hardware_admission=False)
    config = put(output/'prepared-task/ISOLATED-CONFIG.json', isolated)
    env = dict(PATH='/usr/bin:/bin', PYTHONDONTWRITEBYTECODE='1', ROS_DOMAIN_ID='209', ROS_LOCALHOST_ONLY='1')
    command = [sys.executable, '-B', str(Path(__file__).resolve()), '--isolated-child','owner',
        '--config',config['path'],'--supervisor',supervisor]
    started = time.monotonic()
    with (output/'parent.stdout').open('x') as stdout, (output/'parent.stderr').open('x') as stderr:
        child = subprocess.Popen(command, env=env, stdout=stdout, stderr=stderr, start_new_session=True)
        try:
            returncode = child.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait(timeout=3)
            raise RuntimeError('Isolated parent exceeded the fixed startup budget')
    owner_path = workflow/'owner/RESULT.json'; monitor_path = workflow/'monitor/RESULT.json'
    owner = json.loads(owner_path.read_text()); monitor = json.loads(monitor_path.read_text())
    assert returncode == 1 and owner['problem'] == repr(RuntimeError('Source ended before READY')), owner['problem']
    assert not owner['enable_gate_completed'] and not owner['full_protocol_complete']
    assert owner['stop'] is None and monitor['stop'] is None
    assert len(owner['children']) == 2 and all(not row['forced'] for row in owner['children'])
    assert len(owner['events']) >= 2 and any(row['type']=='ISOLATED_SOURCE_STARTED' for row in owner['events'])
    for role in ('owner','monitor'):
        assert (workflow/role/'ISOLATED-OBSERVER-ENTERED.json').exists()
    launches = [json.loads((output/(role+'-isolated-launch.json')).read_text())
                if (output/(role+'-isolated-launch.json')).exists()
                else json.loads((output/'prepared-task'/(role+'-isolated-launch.json')).read_text())
                for role in ('monitor','source_fixture')]
    for row in launches:
        assert not Path('/proc',str(row['pid'])).exists(), row['pid']
    report = dict(passed=True, at=time.monotonic(), duration_s=time.monotonic()-started,
        source=reference(__file__), preparer=reference(inspect.getsourcefile(prepare_base)),
        previous_preparer=before_ref, previous_failure=old_failure, task_input=original_config,
        retained_supervisor=supervisor_ref, actual_preparation=base, isolated_configuration=config,
        prepared_output_unmodified_before_parent=True, duplicate_output_rejected=True,
        actual_parent_command=command, actual_parent_pid=child.pid, returncode=returncode,
        owner=reference(owner_path), monitor=reference(monitor_path), children=launches,
        isolated_parent_calls=1, actual_controller_startups=0, source_binary_executions=0,
        hardware_calls=0, no_network_or_devices=True, full_protocol_qualified=False,
        scope='Original __main__ and complete run function create role outputs, initialize inert observers, start two real isolated children and retire them. Source exits before READY. No real Observer, source, ROS transport, STOP proof or motion qualification.')
    return put(output/'REVIEW.json', report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task-config'); parser.add_argument('--task-config-sha256')
    parser.add_argument('--previous-preparer'); parser.add_argument('--output')
    parser.add_argument('--isolated-child', choices=['owner','monitor','source_fixture'])
    parser.add_argument('--config'); parser.add_argument('--supervisor')
    args = parser.parse_args()
    if args.isolated_child:
        isolated_child(args.isolated_child, args.config, args.supervisor)
    else:
        if not all((args.task_config,args.task_config_sha256,args.previous_preparer,args.output)):
            parser.error('Qualification requires pinned task config, previous preparer and new output directory')
        print(json.dumps(qualify(args)))


if __name__ == '__main__':
    main()
