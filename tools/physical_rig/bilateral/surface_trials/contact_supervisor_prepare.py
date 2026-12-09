"""Prepare unselected parent/monitor copies with event-relative C withdrawal.

No runtime launch. Geometry, controller/model binding and hardware admission
remain deliberately absent. The original342 supervisor files stay immutable.
"""
import hashlib
from pathlib import Path
import shutil


def replace_once(text, old, new):
    assert text.count(old) == 1, old
    return text.replace(old, new)


def install(parent, destination, producer_sha):
    assert isinstance(producer_sha, str) and len(producer_sha) == 64 and all(c in '0123456789abcdef' for c in producer_sha)
    parent, destination = Path(parent), Path(destination)
    for line in (parent / 'SOURCE-SHA256.txt').read_text().splitlines():
        digest, relative = line.split('  ', 1)
        assert hashlib.sha256((parent / relative).read_bytes()).hexdigest() == digest
    shutil.copytree(parent, destination)
    here = Path(__file__).resolve().parent
    for name in ('contact_release_trigger.py', 'contact_release_witness.py', 'contact_c_proof.py'):
        shutil.copyfile(here / name, destination / name)
    old = destination / 'c26_contract.py'
    old.rename(destination / 'c26_base.py')
    with old.open('x') as stream:
        stream.write('from c26_base import *\nimport c26_base as _base\nfrom contact_c_proof import derive\nC26Proof = derive(_base)\n')
    trial = destination / 'trial_contract.py'
    text = trial.read_text()
    text = replace_once(text, "PROTOCOL = 'bilateral_binpositionloadingff_K500_moving_release_chronology_v2'", "PROTOCOL = 'contact_moving_unload_v1'")
    text = replace_once(text, 'LIMITS = dict(speed=.5, travel=.20, torque=.8)', 'LIMITS = dict(speed=.5, travel=.05, torque=.8)')
    trial.chmod(0o644)
    trial.write_text(text)

    monitor = destination / 'monitor/stop_monitor.DRAFT.py'
    text = monitor.read_text()
    for old in ('proof.plan_started+26.', 'proof.plan_started + 26.', 'self.c26.plan_started+26.', 'monitor.c26.plan_started+26.'):
        text = text.replace(old, old.split('.plan_started')[0] + '.plan_end')
    text = replace_once(text, "'recorder_finish_reserve_s')}", "'recorder_finish_reserve_s', 'release_face')}")
    text = replace_once(text, 'def validate_config(c, now=None):', '''def validate_config(c, now=None):
    if c.get('release_face') not in ('upper', 'lower'):
        raise ValueError('Explicit mapped release face required')''')
    text = replace_once(text, "config['bus_identity']['epoch'], now, config['native_entry'])", "config['bus_identity']['epoch'], now, config['native_entry'], release_face=config['release_face'])")
    text = replace_once(text, '        self.c_release_announced = None', '        self.c_release_announced = None\n        self.release_bound_emitted = False')
    text = replace_once(text, '        end=proof.plan_end\n        return (all(math.isfinite', '''        if proof.binding is not None and proof.binding.event_time is None:
            return (proof.awaiting_release_binding(now) and all(math.isfinite(v) for v in (now, row['receive_time']))
                    and proof.plan_started <= row['receive_time'] <= now
                    and 0 <= now-row['receive_time'] < .020 and row['motor_id']==3
                    and row['target_active'] is False and row['applied_target_sequence']==0)
        end=proof.plan_end
        return (all(math.isfinite''')
    text = replace_once(text, "        end=proof.plan_end; row=entry['sample']; rx=row['receive_time']", '''        end=proof.plan_end; row=entry['sample']; rx=row['receive_time']
        if proof.binding is None or proof.binding.verified is None or not self.eligible(proof,row,entry['callback'],1):
            return None''')
    text = replace_once(text, "        end=proof.plan_end\n        if proof.failure:", '''        if proof.binding is not None and proof.binding.verified is None:
            if proof.awaiting_release_binding(now):
                return 'pending'
            self.failure='Unbound final sample exceeded release event deadline'
            return 'stop'
        end=proof.plan_end
        if proof.failure:''')
    text = replace_once(text, '            if self.c26.plan_started is not None and self.c26.neutral_first is None and \\\n                    now < self.c26.plan_end and', '''            if self.c26.plan_started is not None and row['phase']==2 and row['status']==1 and \\
                    row['error']=='Source requested neutral output' and row['output_inhibited'] and \\
                    not row['active_source'] and not row['target_active']:
                self.c26.notice_transition(now)
            if self.c26.plan_started is not None and self.c26.neutral_first is None and \\
                    now < self.c26.plan_end and not self.c26.awaiting_release_binding(now) and''')
    text = replace_once(text, "        if row['target_active']:\n            sequence = row['applied_target_sequence']", '''        if axis==3 and self.terminal is None and self.c26.binding is not None and not row['target_active'] and \\
                self.applied_sequence[3] is not None and (self.c26.binding.event_time is None or row['receive_time']<self.c26.plan_end):
            self.c26.notice_transition(now)
        if row['target_active']:
            sequence = row['applied_target_sequence']''')
    text = replace_once(text, '        self.emit_active_if_ready(now)\n\n    def tx(self, frame, now):', '''        if self.terminal is None:
            self.c_evidence('observe_feedback', now, axis, row)
        self.emit_active_if_ready(now)

    def tx(self, frame, now):''')
    text = replace_once(text, "if kind in ('C_DISCOVERY', 'C_START'):", "if kind in ('C_DISCOVERY', 'C_START', 'C_RELEASE'):")
    text = replace_once(text, "            elif kind in ('C_ENABLE', 'C_ARM', 'C_START', 'C_FD'):", '''            elif kind == 'C_RELEASE':
                if self.begin_at is None or type(message['metadata']) is not dict or \\
                        message['phase_sent'] != message['metadata'].get('host_time'):
                    raise ValueError('Release needs current AB window and matching event fence')
                self.c26.bind_release(message['metadata'], now)
                self.ping = message['sent_time']
            elif kind in ('C_ENABLE', 'C_ARM', 'C_START', 'C_FD'):''')
    text = replace_once(text, "        self.c_evidence('tick', now)\n        if self.terminal is not None:", '''        self.c_evidence('tick', now)
        if self.terminal is None and not self.release_bound_emitted and self.c26.binding is not None and self.c26.binding.verified is not None:
            self.release_bound_emitted = True
            self.event('C_RELEASE_BOUND', now, phase_sent=self.c26.binding.event_time,
                       proof=self.c26.binding.verified)
        if self.terminal is not None:''')
    compile(text, str(monitor), 'exec')
    monitor.chmod(0o644)
    monitor.write_text(text)

    runner = destination / 'parent_runner.DRAFT.py'
    text = runner.read_text()
    text = replace_once(text, 'ACTUAL_SELECTED = True  # ROOT selected this startup contract; exact software/admission is still required.',
                        'ACTUAL_SELECTED = False  # Preparation only: fresh geometry, model and complete admission are absent.')
    text = replace_once(text, "PRODUCER_SHA = '63d2822d1273cfb89c812fd6e1447bfbeaaafa81586f845709f4b35bbb45ae81'", "PRODUCER_SHA = '" + producer_sha + "'")
    text = text.replace('cproof.plan_started+C_DURATION', 'cproof.plan_end')
    text = text.replace('cproof.plan_started+C_FD_MAX', 'cproof.fd_deadline')
    text = replace_once(text, "process_boot, mc['native_entry'])", "process_boot, mc['native_entry'], release_face=mc['release_face'])")
    text = replace_once(text, '    cproof = None', '    cproof = None\n    moving_release_event = [None]')
    text = replace_once(text, "        elif kind == 'bilateral': controllers[0] = message", '''            if cproof is not None and terminal is None:
                row = {key: getattr(message,key) for key in ('feedback_count','receive_time','position','absolute_position_valid','target_active')}
                candidate = cproof.observe_feedback(axis,row,received[(kind,axis)])
                if candidate is not None and moving_release_event[0] is None:
                    native_failure()
                    now=time.monotonic()
                    require(now<=candidate['host_time']+.004,'Moving release dispatch missed4ms')
                    require(cproof.bind_release(candidate,now) is not None,'Parent motion packets not independently bound')
                    moving_release_event[0]=copy.deepcopy(candidate)
                    producer.send('RELEASE '+format(candidate['host_time'],'.17f')+'\\n')
                    monitor_send('C_RELEASE',phase_sent=candidate['host_time'],metadata=candidate)
                    result['moving_release_event']=copy.deepcopy(candidate)
                    result['moving_release_dispatched']=time.monotonic()
                    require(result['moving_release_dispatched']<=candidate['host_time']+.004,'Release dispatch returned late')
                    event('C_MOVING_RELEASE_DISPATCH',witness=candidate)
        elif kind == 'bilateral': controllers[0] = message''')
    text = replace_once(text, "            row = message_to_ordereddict(message)\n            if method == 'reply':", '''            row = message_to_ordereddict(message)
            if method in ('control_request','reply'):
                row['source_stamp_ns']=row['header']['stamp']['sec']*1000000000+row['header']['stamp']['nanosec']
                row['source_now_ns']=node.get_clock().now().nanoseconds
            if method == 'reply':''')
    text = replace_once(text, "                producer_summary.get('planned_duration') == C_DURATION and", '''                producer_summary.get('planned_duration') == C_DURATION and
                producer_summary.get('release_protocol') == 'contact_moving_unload_v1' and
                cproof.binding is not None and cproof.binding.verified is not None and
                cproof.withdrawal_confirmed is not None and
                producer_summary.get('release_trigger') == cproof.binding.event_time and
                cproof.binding.event_time <= producer_summary.get('ended',float('inf')) <= cproof.binding.event_time+.004 and''')
    text = replace_once(text, "        result['scope'] = 'Finite shaped K500/C-only26 source/guard/stop evidence. Source-neutral floor MIT is not physical zero torque. Independent saved raw/typed audit must prove100ms neutral, matchedCoff thenABACTIVE5s, and fullfreshABCoff2s. Contact, motion and detachment are separate; no highK, material, transparency or goal qualification.'", "        result['scope'] = 'Event-bound contact withdrawal evidence. Source-neutral floor MIT is not physical zero torque. Variable-end raw audit must prove motion before actualzero, source/zero4ms, neutral100ms, C-off AB5s and fresh ABC-off2s. No material, fullK, transparency or goal qualification.'")
    compile(text, str(runner), 'exec')
    runner.chmod(0o644)
    runner.write_text(text)
    (destination / 'SOURCE-SHA256.txt').rename(destination / 'PARENT-SOURCE-SHA256.txt')
    (destination / 'MANIFEST.json').rename(destination / 'PARENT-MANIFEST.json')
    files = sorted(p for p in destination.rglob('*') if p.is_file())
    with (destination / 'SOURCE-SHA256.txt').open('x') as stream:
        for path in files:
            stream.write(hashlib.sha256(path.read_bytes()).hexdigest() + '  ' + str(path.relative_to(destination)) + '\n')


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('parent', type=Path)
    parser.add_argument('destination', type=Path)
    parser.add_argument('--producer-sha', required=True)
    args = parser.parse_args()
    install(args.parent, args.destination, args.producer_sha)
