"""Read C capabilities and apply the exact selected parent's current predicate.

Historical regression comparisons belong in offline tests. A live preflight
must not require an obsolete program to fail, especially when both program
paths have been rebound to the same selected parent.
"""
import ast
import copy
import hashlib
import json
from pathlib import Path
import time


def expression(path):
    tree = ast.parse(Path(path).read_text())
    calls = [node for node in ast.walk(tree)
             if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
             and node.func.id == 'require' and len(node.args) == 2
             and isinstance(node.args[1], ast.Constant)
             and node.args[1].value == 'Original C capability envelope']
    if len(calls) != 1:
        raise ValueError('One exact selected parent capability predicate required')
    return compile(ast.Expression(calls[0].args[0]), str(path), 'eval')


def check(node, ex, supervisor, output):
    from rosidl_runtime_py.convert import message_to_ordereddict
    from dm_motor_interfaces.msg import MotorRequest
    from dm_motor_control.topic_client import motor_topics

    parent = Path(supervisor) / 'parent_runner.DRAFT.py'
    selected = dict(path=str(parent), sha256=hashlib.sha256(parent.read_bytes()).hexdigest())
    predicate = expression(parent)
    channel = motor_topics(node, '/motor_3')
    channel.client_id = 'private980_capability_readonly'
    channel.sequence = 700000000
    started = time.monotonic()
    deadline = started + 2.
    future = channel.endpoint('get_capabilities').call_async(MotorRequest())
    while not future.done() and time.monotonic() < deadline:
        ex.spin_once(timeout_sec=.001)
    finished = time.monotonic()
    cap = future.result() if future.done() else None
    response = message_to_ordereddict(cap) if cap is not None else None
    output = Path(output)
    # Preserve the actual reply before evaluating it, including a rejection.
    with (output / 'C-CAPABILITY-RESPONSE.json').open('x') as stream:
        json.dump(dict(started=started, finished=finished, timeout=not future.done(),
                       selected_parent=selected, capability=response, read_only=True,
                       hardware_admission=False), stream, indent=2)
    if not future.done():
        raise TimeoutError('Fresh C capability timeout')
    if hashlib.sha256(parent.read_bytes()).hexdigest() != selected['sha256']:
        raise ValueError('Selected parent changed during capability read')
    accepted = lambda value: eval(predicate, {'cap': value})
    if not accepted(cap):
        raise ValueError('Current C capability does not satisfy selected parent')
    negatives = []
    for key, value in [('simulated', False), ('backend', 'serial'), ('ready', False),
                       ('success', False), ('profile', 'wrong'), ('name', 'motor_2'),
                       ('control_rate', 499.)]:
        bad = copy.deepcopy(cap)
        setattr(bad, key, value)
        if accepted(bad):
            raise ValueError('Selected capability predicate accepts invalid ' + key)
        negatives.append(key)
    for key, value in [('control_rate', 499.), ('state_rate', 499.),
                       ('feedback_timeout', .09), ('watchdog_timeout', .11),
                       ('command_timeout', .13)]:
        bad = copy.deepcopy(cap)
        setattr(bad.configuration, key, value)
        if accepted(bad):
            raise ValueError('Selected capability predicate accepts invalid configuration.' + key)
        negatives.append('configuration.' + key)
    with (output / 'C-CAPABILITY-PREFLIGHT.json').open('x') as stream:
        json.dump(dict(passed=True, capability=response, selected_parent=selected,
                       selected_predicate_passed=True, negative_cases=negatives,
                       read_only=True, hardware_admission=False), stream, indent=2)
