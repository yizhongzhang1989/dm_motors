"""Install the narrowly scoped role split into a copied fixed-contact supervisor.

This changes no source, driver, controller, hardware or existing trial artifact.
The independent monitor explicitly keeps the original 4 ms evidence deadline.
"""
from pathlib import Path
import ast
import difflib
import hashlib


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError('Expected exactly one frozen source fragment: ' + old[:100])
    return text.replace(old, new, 1)


def install(directory):
    directory = Path(directory)
    names = ('moving_unloaded_c_proof.py', 'fixed_reverse_held_release.py',
             'withdrawn_target_reply.py', 'parent_runner.DRAFT.py', 'monitor/stop_monitor.DRAFT.py')
    before = {name: (directory/name).read_text() for name in names}
    changed = dict(before)
    s = before['moving_unloaded_c_proof.py']
    s = 'from withdrawal_evidence_roles import evidence_deadline, MONITOR_ROLE\n' + s
    s = replace_once(s, 'release_face, detect_motion=True, **kwargs',
                     'release_face, detect_motion=True, evidence_role=MONITOR_ROLE, **kwargs')
    s = replace_once(s, '            super().__init__(*args, **kwargs)',
                     '            self.evidence_role = evidence_role\n'
                     '            self.evidence_deadline = evidence_deadline(evidence_role)\n'
                     '            super().__init__(*args, **kwargs)')
    s = replace_once(s, 'WithdrawnTargetReply(self.sources[3])',
                     'WithdrawnTargetReply(self.sources[3], evidence_deadline=self.evidence_deadline)')
    s = replace_once(s, 'ReleaseBinding(self.plan_started, self.release_face, direction_c=C_RELEASE_DIRECTION, windows=AUDITED_WINDOWS)',
                     'ReleaseBinding(self.plan_started, self.release_face, direction_c=C_RELEASE_DIRECTION, windows=AUDITED_WINDOWS, evidence_deadline=self.evidence_deadline)')
    s = replace_once(s,
        "                if not end <= zero['time'] <= end + NEUTRAL_DEADLINE or zero['observed_at'] > end + NEUTRAL_DEADLINE:\n"
        "                    self.fail('Actual first C zero outside event+4ms evidence bound')\n"
        "                    return",
        "                if not end <= zero['time'] <= end + NEUTRAL_DEADLINE:\n"
        "                    self.fail('Actual first C zero outside event+4ms actuation bound')\n"
        "                    return\n"
        "                if zero['observed_at'] > end + self.evidence_deadline:\n"
        "                    self.fail(f'C zero evidence outside event+{self.evidence_deadline*1000:g}ms observer bound')\n"
        "                    return")
    for fragment in ("request['observed_at'] <= end + NEUTRAL_DEADLINE",
                     "reply['observed_at'] <= end + NEUTRAL_DEADLINE",
                     "request['source_clock_after_ns']*1e-9 <= end + NEUTRAL_DEADLINE",
                     'now <= end + NEUTRAL_DEADLINE',
                     'now > self.binding.event_time + NEUTRAL_DEADLINE'):
        s = replace_once(s, fragment, fragment.replace('NEUTRAL_DEADLINE', 'self.evidence_deadline'))
    s = replace_once(s, "self.fail('C zero and source ACK unproved by event+4ms')",
                     "self.fail(f'C zero and source ACK unproved by event+{self.evidence_deadline*1000:g}ms')")
    s = replace_once(s, 'event_relative_limits=dict(first_zero_and_source_ack=.004, raw_fd=.190, fd_reply=.050)',
                     'event_relative_limits=dict(raw_first_zero=.004, observer_role=self.evidence_role, '
                     'zero_and_source_ack_observation=self.evidence_deadline, raw_fd=.190, fd_reply=.050)')
    changed['moving_unloaded_c_proof.py'] = s

    s = before['fixed_reverse_held_release.py']
    s = 'from withdrawal_evidence_roles import validate_evidence_deadline\n' + s
    s = replace_once(s, 'windows=AUDITED_WINDOWS):', 'windows=AUDITED_WINDOWS, evidence_deadline=.004):')
    s = replace_once(s, '        self.witness = Witness(go_time)',
                     '        self.evidence_deadline = validate_evidence_deadline(evidence_deadline)\n'
                     '        self.witness = Witness(go_time)')
    assert s.count('self.plan_end+DEADLINE') == 2
    s = s.replace('self.plan_end+DEADLINE', 'self.plan_end+self.evidence_deadline')
    for text in ('No source transition by fixed endpoint+4ms', 'Source transition outside fixed held endpoint+4ms'):
        s = replace_once(s, repr(text), 'f'+repr(text.replace('4ms', '{self.evidence_deadline*1000:g}ms')))
    changed['fixed_reverse_held_release.py'] = s

    s = before['withdrawn_target_reply.py']
    s = 'from withdrawal_evidence_roles import validate_evidence_deadline, RAW_ZERO_DEADLINE\n' + s
    s = replace_once(s, 'def __init__(self, source):', 'def __init__(self, source, *, evidence_deadline=.004):')
    s = replace_once(s, '        self.source = source',
                     '        self.DEADLINE = validate_evidence_deadline(evidence_deadline)\n        self.source = source')
    s = replace_once(s, "raise ValueError('Withdrawn target evidence missing by event+4ms')",
                     "raise ValueError(f'Withdrawn target evidence missing by event+{self.DEADLINE*1000:g}ms')")
    s = replace_once(s, "end <= withdrawal['first_zero']['time'] <= withdrawal['confirmed_at'] <= now <= end + self.DEADLINE",
                     "end <= withdrawal['first_zero']['time'] <= end + RAW_ZERO_DEADLINE and\n"
                     "                withdrawal['first_zero']['time'] <= withdrawal['confirmed_at'] <= now <= end + self.DEADLINE")
    s = replace_once(s, "scope='One old target rejected after source NEUTRAL; original 4ms raw-zero/ACK proof required'",
                     "raw_zero_deadline=RAW_ZERO_DEADLINE, observer_evidence_deadline=self.DEADLINE, "
                     "scope='One old target rejected after source NEUTRAL; raw zero4ms and role-bound observer proof required'")
    changed['withdrawn_target_reply.py'] = s

    s = before['parent_runner.DRAFT.py']
    s = replace_once(s, "process_boot, mc['native_entry'], release_face=mc['release_face'])",
                     "process_boot, mc['native_entry'], release_face=mc['release_face'], evidence_role='coordinator_parent')")
    changed['parent_runner.DRAFT.py'] = s
    s = before['monitor/stop_monitor.DRAFT.py']
    s = replace_once(s, "release_face=config['release_face'], detect_motion=False)",
                     "release_face=config['release_face'], detect_motion=False, evidence_role='independent_monitor')")
    changed['monitor/stop_monitor.DRAFT.py'] = s
    for name, text in changed.items():
        ast.parse(text, filename=name)
    helper = Path(__file__).with_name('withdrawal_evidence_roles.py')
    helper_target = directory/helper.name
    if helper_target.exists():
        raise ValueError('Role helper already installed')
    helper_target.write_bytes(helper.read_bytes())
    result = []
    for name, text in changed.items():
        (directory/name).write_text(text)
        result.append(dict(path=name, before_sha256=hashlib.sha256(before[name].encode()).hexdigest(),
            after_sha256=hashlib.sha256(text.encode()).hexdigest(),
            diff=''.join(difflib.unified_diff(before[name].splitlines(True),text.splitlines(True),fromfile='before/'+name,tofile='after/'+name))))
    return result
