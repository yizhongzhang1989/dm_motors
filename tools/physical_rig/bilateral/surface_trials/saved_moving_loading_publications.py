"""New finite motion-trigger protocol, preserving the original publication audit.

The complete base plan remains26s. A successful moving trial consumes only its
prefix. Publications already in flight may complete before RELEASE reception;
none may complete after that reception or the immutable26s ceiling.
"""
import inspect
import json
from pathlib import Path

from audit_adaptive_loading_trace import audit as audit_source
from saved_unloaded_moving_release import PROTOCOL, require, finite


def audit_publications(canon, commands, targets, controls, replies, producer,
                       config, start, plan_path, audit, complete, event_end,
                       trace_path, witness_path, commands_path):
    require(complete is True, 'This normal-protocol auditor cannot qualify an aborted run')
    require(producer['success'] is True and producer['release_protocol'] == PROTOCOL and
            producer['planned_duration'] == 26. and producer['started'] == start and
            finite(event_end) and producer['release_trigger'] == event_end,
            'Successful moving-unloaded producer identity required')
    moving = producer['reason'] == 'moving_release'
    require((moving and start+23.5 <= event_end < start+25.9) or
            (producer['reason'] == 'no_motion_before_fixed_end' and event_end == start+26.),
            'Producer event window or fallback differs')
    receipt = producer['release_received']
    require(finite(receipt) and finite(producer['ended']) and
            event_end <= receipt <= producer['ended'] <= event_end+.004,
            'Producer release receipt/end deadline')
    require(commands == canon.saved_rows(Path(commands_path), canon.core.Audit()),
            'Publication arguments differ from saved source log')
    source = audit_source(commands_path, trace_path, witness_path, plan_path,
                          require_complete=not moving)
    values = [json.loads(line) for line in Path(trace_path).open()]
    outputs = {row['sequence']: row['requested'] for row in values}
    require(len(outputs) == len(values), 'Repeated adaptive source sequence')

    def allowed_publication(row):
        before, after = row['monotonic_before'], row['monotonic_after']
        return (finite(before) and finite(after) and start <= before <= after < start+26. and
                before < start+26.-.001 and (after <= receipt if moving else after < event_end))

    text = inspect.getsource(canon.c_publications)
    replacements = [
        ('        expected = plan[bisect_right(times, t)-1]\n',
         "        expected = plan[bisect_right(times, t)-1]\n        if r['phase'] == 'plan':\n            expected = dict(expected, torque=verified_adaptive_outputs[sequence])\n"),
        ('len(planned) >= .95*13000', 'len(planned) >= .95*500*(publication_end-start)'),
        ('all(start <= r[\'monotonic_before\'] <= r[\'monotonic_after\'] < event_end for r in planned)',
         'all(allowed_publication(r) for r in planned)'),
        ("event_end-planned[-1]['monotonic_before']", "publication_end-planned[-1]['monotonic_before']"),
        ("'C_fixed26_full_plan_publication_count_and_endpoint'", "'C_event_complete_publication_count_and_endpoint'"),
        ("'C_fixed26_publication_gap'", "'C_event_publication_gap'"),
    ]
    for before, after in replacements:
        require(text.count(before) == 1, 'Frozen publication auditor changed: '+before)
        text = text.replace(before, after)
    publication_end = receipt if moving else event_end
    scope = dict(canon.__dict__, verified_adaptive_outputs=outputs,
                 publication_end=publication_end, allowed_publication=allowed_publication)
    exec(compile(text, 'verified_moving_unloaded_c_publications', 'exec'), scope)
    result = scope['c_publications'](commands, targets, controls, replies, producer,
        config, start, plan_path, audit, complete, event_end)
    return dict(result, adaptive_source=source, motion_event=moving, event_end=event_end,
                source_release_received=receipt, publication_coverage_end=publication_end,
                scope=result['scope']+'; new finite protocol and adaptive FF independently verified; full original source/target/NEUTRAL checks retained')
