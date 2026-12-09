"""Prepare an UNBOUND saved-CAN auditor from the frozen342 raw audit.

Only event timing and the contact travel protocol change here. Controller,
geometry, runtime, native tuple and complete source pins must be rebound after
current-anchor admission. The resulting script refuses full capture execution
until that separate concrete binding is implemented and reviewed.
"""
import ast
import hashlib
from pathlib import Path


def prepare(parent,destination):
    parent,destination=Path(parent),Path(destination)
    text=parent.read_text();original=text
    def change(before,after):
        nonlocal text
        assert text.count(before)==1,before
        text=text.replace(before,after)
    change('import argparse','import argparse\n'
        'from contact_saved_event import moving_event\n'
        'from contact_saved_withdrawal import moving_zero_and_fd as c_zero_and_fd\n'
        'ACTUAL_AUDIT_BOUND = False')
    node=next(n for n in ast.parse(text).body if isinstance(n,ast.FunctionDef) and n.name=='c_zero_and_fd')
    lines=text.splitlines(keepends=True);del lines[node.lineno-1:node.end_lineno];text=''.join(lines)
    change("abs(r['position']-origins[a]) <= .20", "abs(r['position']-origins[a]) <= .05")
    change('dict(speed=.5, travel=.20, torque=.8)', 'dict(speed=.5, travel=.05, torque=.8)')
    change("C_active_final5s=[parent['start']+21., parent['start']+26.]",
           "C_active_final5s=[parent['moving_release_event']['host_time']-5., parent['moving_release_event']['host_time']],\n"
           "                           C_firstzero_full5s=[parent['c26']['first_raw_zero'], parent['c26']['first_raw_zero']+5.]")
    change('def c_publications(commands, targets, controls, replies, producer, config, start, plan_path, audit, complete):',
           'def c_publications(commands, targets, controls, replies, producer, config, start, plan_path, audit, complete, event_end):')
    change("n['valid_for'] == .05 and start+(26. if complete else 0.) <= n['monotonic_before'] <= n['monotonic_after'], 'C_source_NEUTRAL_log')",
           "n['valid_for'] == .05 and (event_end if complete else start) <= n['monotonic_before'] <= n['monotonic_after'] and\n"
           "        (not complete or n['monotonic_after'] <= event_end+.004), 'C_source_NEUTRAL_log')\n"
           "    audit.require(commands[-1] is n and all(r['monotonic_after'] <= n['monotonic_before'] for r in points),\n"
           "                  'C_setpoint_after_selected_NEUTRAL')")
    change('def native_transactions(rows, output_rows, registers, identities, sources, bus_epoch, start, audit, observed_end, complete):',
           'def native_transactions(rows, output_rows, registers, identities, sources, bus_epoch, start, audit, observed_end, complete, event_end):')
    change('        for lo, hi in zip(PHASES, PHASES[1:]):',
           '        phase_edges = [p for p in PHASES if p < event_end-start] + [event_end-start]\n'
           '        for lo, hi in zip(phase_edges, phase_edges[1:]):')
    change("'native80_fixed_phase_coverage'", "'native80_event_truncated_phase_coverage'")
    change('mon_c, parent_c):\n    end = start+26.', 'mon_c, parent_c, event_end):\n    end = event_end')
    change('def run_saved(manifest, report, audit):\n',
           "def run_saved(manifest, report, audit):\n"
           "    check(ACTUAL_AUDIT_BOUND is True, 'Moving-contact audit is unbound: current geometry/controller/source/native-envelope admission required')\n")
    change('    prefix_end = min(observed_end, start+26.)',
           "    event_end = start+26.\n"
           "    if complete:\n"
           "        report['moving_event'] = moving_event(parent, monitor, producer, feedback, events, mc['release_face'])\n"
           "        event_end = report['moving_event']['end']\n"
           "    prefix_end = min(observed_end, event_end)")
    change('        requested_duration=26., complete_26s=complete, fixed_final5s_available=observed_end >= start+26.,',
           '        maximum_plan_duration=26., requested_event_end=event_end, event_protocol_complete=complete,\n'
           '        event_final5s_available=complete and observed_end >= event_end,')
    change('config, start, files[\'C-plan.csv\'], audit, complete)',
           'config, start, files[\'C-plan.csv\'], audit, complete, event_end)')
    change("identities, sources, mc['bus_identity']['epoch'], start, audit, min(observed_end, start+26.), complete)",
           "identities, sources, mc['bus_identity']['epoch'], start, audit, prefix_end, complete, event_end)")
    change("events, start, audit)\n        audit.require(report['C_publications']",
           "events, start, audit, report['C_publications'])\n        audit.require(report['C_publications']")
    change("report['C_zero_FD'], monitor['C26'], parent['c26'])",
           "report['C_zero_FD'], monitor['C26'], parent['c26'], event_end)")
    ast.parse(text)
    # Verify the codec, source lineage, native estimate, stop and binding cores
    # have not been silently rewritten while replacing end-time assumptions.
    def functions(value):
        return {n.name:ast.dump(n,include_attributes=False) for n in ast.parse(value).body if isinstance(n,ast.FunctionDef)}
    old,new=functions(original),functions(text)
    changed={n for n in old if n not in new or old[n]!=new[n]}
    assert changed=={'match_feedback','withdrawal_windows','c_publications','c_zero_and_fd',
                    'native_transactions','active_plan_window','binding','run_saved'},changed
    with destination.open('x') as f:f.write(text)
    return dict(parent=dict(path=str(parent),sha256=hashlib.sha256(parent.read_bytes()).hexdigest()),
        output=dict(path=str(destination),sha256=hashlib.sha256(destination.read_bytes()).hexdigest()),
        changed_functions=sorted(changed),unchanged_functions=sorted(set(old)-changed),
        actual_audit_bound=False,remaining_binding=['current native anchors and geometry','current C plan',
            'controller profile/gains and native tuple envelope','all source/runtime/process/model admission pins'],
        scope='Integrated event call path only. Full capture execution is refused until actual admission is bound.')
