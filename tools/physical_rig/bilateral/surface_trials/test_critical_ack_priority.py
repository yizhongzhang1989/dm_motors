"""Executor isolation and exact-callback tests; no motor or ROS I/O."""
import ast
import copy
import math
from collections import Counter, deque
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
import critical_ack_source

ROOT = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
ORIGINAL = ROOT/'shelf-bound-K1000-365/monitor/stop_monitor.DRAFT.py'


def extract(text, name, scope):
    function = next(x for x in ast.walk(ast.parse(text))
                    if isinstance(x, (ast.FunctionDef, ast.ClassDef)) and x.name == name)
    exec(compile(ast.Module(body=[function], type_ignores=[]), '<frozen callback>', 'exec'), scope)
    return scope[name]


def test_only_runtime_main_and_no_endpoints_or_guards_removed():
    old = ORIGINAL.read_text()
    new = critical_ack_source.monitor(old)
    definitions = lambda s: {x.name: ast.dump(x) for x in ast.parse(s).body
                            if isinstance(x, (ast.FunctionDef, ast.ClassDef)) and x.name != 'main'}
    assert definitions(new) == definitions(old)
    for method in ('create_subscription', 'create_publisher', 'create_client'):
        assert new.count(method+'(') == old.count(method+'(')
    guards = lambda s: Counter(ast.dump(x) for x in ast.walk(ast.parse(s))
                               if isinstance(x, ast.Assert) or isinstance(x, ast.Call)
                               and isinstance(x.func, ast.Name) and x.func.id == 'require')
    assert guards(new) == guards(old)
    assert 'QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT' in new
    with pytest.raises(ValueError):
        critical_ack_source.monitor(new)


def callback_fixture():
    text = critical_ack_source.monitor(ORIGINAL.read_text())
    clock = [10.001]
    scope = dict(copy=copy, math=math)
    first_type = extract(text, 'FirstNeutralReply', scope)
    first = first_type('selected')
    received = []

    def original_reply(message):
        row = dict(vars(message), source_stamp_ns=12345)
        if first.accept(row, clock[0]):
            received.append((copy.deepcopy(row), clock[0]))

    scope.update(time=NS(monotonic=lambda: clock[0]), critical_count=[0],
                 critical_delivery=dict(callbacks=0, selected_callbacks=0, first=None),
                 monitor=NS(c={'c_source': 'selected'}, first_neutral_reply=first),
                 node=NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=10000000000))),
                 critical_executor=NS(last_message_info={'source_timestamp':1,'received_timestamp':2}),
                 critical_reply=original_reply)
    callback = extract(text, 'neutral_best_effort', scope)
    fields = {k: 0 for k in first_type.FIELDS}
    fields.update(client_id='selected', request_id=1 << 62, kind=2, success=True,
                  operation_ids=[], message='Request sent', source_stamp_ns=12345)
    return callback, scope, received, clock, fields


def test_filter_first_identical_failure_and_timestamp_authority():
    callback, scope, received, clock, fields = callback_fixture()
    for changes in ({'client_id': 'foreign'}, {'kind': 11}, {'request_id': 3}):
        callback(NS(**dict(fields, **changes)))
    assert not received
    # Diagnostics with old timestamps cannot promote a late callback.
    clock[0] = 10.007
    callback(NS(**fields))
    assert received[0][1] == 10.007
    callback(NS(**fields))
    assert len(received) == 1 and scope['monitor'].first_neutral_reply.duplicates == 1
    with pytest.raises(ValueError):
        callback(NS(**dict(fields, success=False)))
    callback, scope, received, clock, fields = callback_fixture()
    callback(NS(**dict(fields, success=False)))
    assert received[0][0]['success'] is False  # Still reaches original rejection.
    assert scope['critical_count'][0] == 1


def test_direct_reader_preserves_message_none_and_exception():
    text=critical_ack_source.monitor(ORIGINAL.read_text())
    cls=extract(text,'CriticalReplyReader',{})
    executor=cls()
    class Handle:
        value=None
        def __enter__(self):return self
        def __exit__(self,*args):pass
        def take_message(self,msg_type,raw):
            assert msg_type=='message' and raw is False
            if isinstance(self.value,Exception):raise self.value
            return self.value
    seen=[]
    handle=Handle(); sub=NS(handle=handle,msg_type='message',raw=False,callback=seen.append)
    executor.subscription=sub
    message=object(); info={'source_timestamp':1,'received_timestamp':2}
    handle.value=(message,info)
    executor.spin_once(timeout_sec=0)
    assert seen==[message] and seen[0] is message
    assert executor.last_message_info is info
    handle.value=None
    executor.spin_once(timeout_sec=0)
    assert seen==[message]
    assert executor.last_message_info is None
    handle.value=RuntimeError('take failure')
    with pytest.raises(RuntimeError,match='take failure'):executor.spin_once(timeout_sec=0)


def test_bounded_priority_includes_its_own_backlog_and_interrupts():
    # Both readers receive the same burst. The dedicated cheap filter must
    # drain its own old samples; it is not modeled as an empty magic ACK lane.
    scope = {}
    drain = extract(ORIGINAL.read_text(), 'bounded_callbacks', scope)
    clock = [10.001]
    seen = []

    class Queue:
        def __init__(self, costs):
            self.jobs = deque(costs)
            self.count = [0]

        def spin_once(self, timeout_sec):
            assert timeout_sec == 0
            if self.jobs:
                cost, ack = self.jobs.popleft()
                clock[0] += cost
                self.count[0] += 1
                if ack:
                    seen.append(clock[0])

    shared = Queue([(cost, False) for _ in range(16) for cost in (.0002, .00002)]
                   + [(.0002, True)])
    while clock[0] < 10.004:
        drain(shared, shared.count, lambda: clock[0], 8, .00035, lambda: False)
        clock[0] += .0004  # Other bounded witness work.
    assert not seen
    clock[0] = 10.001
    priority = Queue([(.00002, False)]*16 + [(.00002, True)])
    drain(priority, priority.count, lambda: clock[0], 32, .00035, lambda: False)
    assert len(seen) == 1 and seen[0] < 10.004
    count = priority.count[0]
    priority.jobs.append((.00002, True))
    drain(priority, priority.count, lambda: clock[0], 32, .00035, lambda: True)
    assert priority.count[0] == count
