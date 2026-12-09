"""Extend the frozen saved publication audit with verified adaptive C FF.

The independent source replay runs first. Only its per-sequence FF replaces
the static base-plan FF in the original ZOH check. Original timestamps,
position/P/D/V, target capture, NEUTRAL request/reply and summary checks stay.
"""
import inspect
import json
from pathlib import Path
from audit_adaptive_loading_trace import audit as audit_source


def audit_publications(canon, commands, targets, controls, replies, producer,
                       config, start, plan_path, audit, complete, event_end,
                       trace_path, witness_path, commands_path):
    if commands != canon.saved_rows(Path(commands_path), canon.core.Audit()):
        # saved_rows adds provenance metadata, so the actual caller must pass
        # the very same saved representation rather than an altered list.
        raise ValueError('Publication arguments differ from saved source log')
    source = audit_source(commands_path, trace_path, witness_path, plan_path,
                          require_complete=complete)
    values = [json.loads(line) for line in Path(trace_path).open()]
    outputs = {row['sequence']: row['requested'] for row in values}
    if len(outputs) != len(values):
        raise ValueError('Repeated adaptive source sequence')
    text = inspect.getsource(canon.c_publications)
    old = '        expected = plan[bisect_right(times, t)-1]\n'
    if text.count(old) != 1:
        raise ValueError('Frozen publication auditor selection changed')
    new = old + "        if r['phase'] == 'plan':\n            expected = dict(expected, torque=verified_adaptive_outputs[sequence])\n"
    text = text.replace(old, new)
    scope = dict(canon.__dict__, verified_adaptive_outputs=outputs)
    exec(compile(text, 'verified_adaptive_c_publications', 'exec'), scope)
    result = scope['c_publications'](commands, targets, controls, replies, producer,
        config, start, plan_path, audit, complete, event_end)
    return dict(result, adaptive_source=source,
                scope=result['scope']+'; adaptive FF independently reconstructed before the original publication/withdrawal checks')
