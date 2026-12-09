"""Regression for a timely source ACK queued behind unrelated ROS work."""
import ast
from collections import Counter, deque
from pathlib import Path
from types import SimpleNamespace

import pytest
import source_priority
import parent_passive

ROOT = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')


def definitions(source):
    return {node.name:ast.dump(node) for node in ast.parse(source).body
            if isinstance(node,(ast.FunctionDef,ast.ClassDef)) and node.name not in ('main','execute')}


def test_existing_proofs_guards_and_endpoint_count_preserved():
    for path,transform in [('monitor/stop_monitor.DRAFT.py',source_priority.monitor),
                           ('parent_runner.DRAFT.py',source_priority.parent)]:
        original=(ROOT/'shelf-bound-K500-304'/path).read_text()
        changed=transform(original)
        assert definitions(changed)==definitions(original)
        def guards(source):
            return Counter(ast.dump(n) for n in ast.walk(ast.parse(source))
                if isinstance(n,ast.Assert) or isinstance(n,ast.Call)
                and isinstance(n.func,ast.Name) and n.func.id=='require')
        assert not guards(original)-guards(changed)
        assert changed.count('create_subscription(')==original.count('create_subscription(')
        assert changed.count('create_publisher(')==original.count('create_publisher(')
        with pytest.raises(ValueError):
            transform(changed)


def test_source_queue_is_serviceable_despite_main_backlog():
    original=(ROOT/'shelf-bound-K500-304/monitor/stop_monitor.DRAFT.py').read_text()
    tree=ast.parse(original)
    node=next(x for x in tree.body if isinstance(x,ast.FunctionDef) and x.name=='bounded_callbacks')
    scope={}
    exec(compile(ast.Module(body=[node],type_ignores=[]),'<existing bounded drain>','exec'),scope)
    clock=[126.001]
    proof=SimpleNamespace(ack=False)
    class Queue:
        def __init__(self,jobs):
            self.jobs=deque(jobs)
            self.count=[0]
        def spin_once(self,timeout_sec):
            assert timeout_sec==0
            if self.jobs:
                self.jobs.popleft()()
                self.count[0]+=1
                clock[0]+=.0001
    noise=lambda:None
    ack=lambda:setattr(proof,'ack',True)
    shared=Queue([noise]*50+[ack])
    while clock[0]<126.004:
        scope['bounded_callbacks'](shared,shared.count,lambda:clock[0],8,.00035,lambda:False)
    assert not proof.ack

    clock[0]=126.001
    source=Queue([ack])
    scope['bounded_callbacks'](source,source.count,lambda:clock[0],8,.00035,lambda:False)
    assert proof.ack and clock[0]<126.004
    # Signal/terminal status still interrupts before any queued callback.
    proof.ack=False
    source=Queue([ack])
    scope['bounded_callbacks'](source,source.count,lambda:clock[0],8,.00035,lambda:True)
    assert not proof.ack


def test_parent_passive_keeps_frame_validation_and_proof_functions():
    original=(ROOT/'shelf-bound-K500-305/parent_runner.DRAFT.py').read_text()
    changed=parent_passive.install(original)
    assert definitions(changed)==definitions(original)
    def function(source,name):
        return ast.dump(next(n for n in ast.walk(ast.parse(source))
                             if isinstance(n,ast.FunctionDef) and n.name==name))
    for name in ('raw','preparation_update','receive','c_observe'):
        assert function(original,name)==function(changed,name)
    assert changed.count('create_publisher(')==original.count('create_publisher(')
    assert "monitor_launch_before+PARENT_READY" in changed
    assert "all(0<=time.monotonic()-p.latest<.020" in changed
    with pytest.raises(ValueError):
        parent_passive.install(changed)
