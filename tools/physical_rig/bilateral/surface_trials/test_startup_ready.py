"""The monitor must not invite BEGIN before its own A/B evidence is ready."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest
from startup_ready import install

ORIGINAL = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/'
                'shelf-bound-K500-315/monitor/stop_monitor.DRAFT.py').read_text()


def methods(source):
    cls = next(n for n in ast.parse(source).body if isinstance(n, ast.ClassDef) and n.name == 'Monitor')
    return {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}


def emitter(source):
    method = methods(source)['emit_active_if_ready']
    scope = {'HEARTBEAT': .2}
    exec(compile(ast.Module(body=[method], type_ignores=[]), '<ACTIVE announcement>', 'exec'), scope)
    return scope['emit_active_if_ready']


def ready():
    events = []
    obj = SimpleNamespace(terminal=None, active_since=10., active_event_emitted=False,
        armed_at=9., begin_at=None, fresh_all=lambda now: True,
        maintenance=SimpleNamespace(closed=lambda: True), bus={'maintenance_owner': ''},
        controller={'phase': 3}, native_checked={1: 1, 2: 1},
        applied_sequence={1: 1, 2: 1}, feedbacks={1: {'target_active': True}, 2: {'target_active': True}},
        event=lambda *a, **k: events.append((a, k)))
    return obj, events


def test_original_race_and_delayed_second_axis():
    old, events = ready(); old.native_checked[2] = 0
    emitter(ORIGINAL)(old, 10.001)
    assert len(events) == 1  # Existing announcement precedes its own BEGIN admission.
    obj, events = ready(); obj.native_checked[2] = 0
    call = emitter(install(ORIGINAL)); call(obj, 10.001)
    assert not events
    obj.native_checked[2] = 1; call(obj, 10.003); call(obj, 10.004)
    assert len(events) == 1 and events[0][1]['active_started'] == obj.active_since == 10.


@pytest.mark.parametrize('missing', ['native_a', 'native_b', 'applied', 'target', 'fresh',
                                    'maintenance', 'owner', 'phase', 'armed', 'terminal'])
def test_missing_original_admission_never_announces(missing):
    obj, events = ready()
    if missing.startswith('native_'): obj.native_checked[1 if missing.endswith('a') else 2] = 0
    elif missing == 'applied': obj.applied_sequence[2] = None
    elif missing == 'target': obj.feedbacks[2]['target_active'] = False
    elif missing == 'fresh': obj.fresh_all = lambda now: False
    elif missing == 'maintenance': obj.maintenance.closed = lambda: False
    elif missing == 'owner': obj.bus['maintenance_owner'] = 'another'
    elif missing == 'phase': obj.controller['phase'] = 2
    elif missing == 'armed': obj.armed_at = None
    else: obj.terminal = 'failure'
    emitter(install(ORIGINAL))(obj, 10.01)
    assert not events and obj.active_since == 10.


def test_late_evidence_does_not_restart_the_original_deadline():
    obj, events = ready()
    emitter(install(ORIGINAL))(obj, 10.201)
    assert not events and obj.active_since == 10.


def test_begin_and_every_guard_stay_unchanged():
    changed = install(ORIGINAL)
    old, new = methods(ORIGINAL), methods(changed)
    assert old.keys() == new.keys()
    for name in old.keys()-{'feedback', 'emit_active_if_ready'}:
        assert ast.dump(old[name]) == ast.dump(new[name]), name
    feedback = new['feedback']
    last = feedback.body.pop()
    assert ast.unparse(last) == 'self.emit_active_if_ready(now)'
    assert ast.dump(old['feedback']) == ast.dump(feedback)
    assert changed.count('create_subscription(') == ORIGINAL.count('create_subscription(')
    assert changed.count('create_publisher(') == ORIGINAL.count('create_publisher(')
    with pytest.raises(ValueError): install(changed)
