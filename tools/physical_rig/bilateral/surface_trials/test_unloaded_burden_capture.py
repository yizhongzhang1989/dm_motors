"""Exercise the full file adapter using explicitly synthetic raw captures."""
import copy
import csv
import json
from pathlib import Path
import struct
import tempfile
import unittest
import numpy as np
import unloaded_burden_capture as loader
import unloaded_burden_evidence as measure
from test_unloaded_burden_evidence import matching


def fixture(root, active):
    root.mkdir()
    go = 100. if active else 200.
    ref = loader.reference
    def write(name, value, lines=False):
        p = root/name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(''.join(json.dumps(v)+'\n' for v in value) if lines else json.dumps(value))
        return ref(p)
    frames, typed, observations = [], [], []
    def frame(kind, axis, ns, data):
        frames.append(dict(kind=kind, can_id=axis, received_steady=ns, length=8,
                           fd=False, error=False, extended=False, rtr=False, data_hex=data.hex()))
    times = np.arange(-10, 13012)/500
    motion = np.array([loader.profile.displacement(float(np.clip(t, 0, 26)), .3) for t in times])
    speeds = np.gradient(motion, times)
    for i, t in enumerate(times):
        ns = round((go+t)*1e9)
        frame('TX', 1, ns-100000, bytes.fromhex('7fff7ff0000007ff'))
        for a, origin, sign, offset in ((1, 6.4, -1, 0.), (2, -4.3, -1 if active else 0, -325.), (3, 7.7, 1, 0.)):
            p = round((origin+sign*motion[i]+12.5)*65535/25)
            v = round((sign*speeds[i]+50)*4095/100)
            torque = np.sign(speeds[i])*(.12 if active else .1) if a == 3 else 0.
            tau = round((torque+10)*4095/20)
            data = bytes([a | (16 if active or a == 3 else 0), p>>8, p&255, v>>4,
                          ((v&15)<<4)|(tau>>8), tau&255, 24, 24])
            at = ns+a*1000
            frame('RX', 0, at, data)
            q, velocity, reported = loader.decode_feedback(data)
            typed.append(dict(axis=a, receive_time=at*1e-9, position=q+offset,
                              native_position=q, velocity=velocity, torque=reported, absolute_position_valid=True))
            if a in (1, 3) and i % 5 == 0:
                value = struct.pack('<f', q)
                tx, rx = ns+a*10000, ns+a*10000+2000
                frame('TX', 2047, tx, bytes([a, 0, 51, 81, 0, 0, 0, 0]))
                frame('RX', 0, rx, bytes([a, 0, 51, 81])+value)
                observations.append(dict(axis=a, valid=True, state=1, tx_steady=tx, rx_steady=rx,
                                         completed_steady=rx+1000, raw_value=struct.unpack('<I', value)[0],
                                         output_position=struct.unpack('<f', value)[0], bus_epoch=42))
    wire = write('wire.jsonl', sorted(frames, key=lambda x:x['received_steady']), True)
    source = write('producer-summary.json', dict(success=True, started=go, source='fixture_C', static_guard_epoch=42,
                   planned_duration=26., actual_duration=26.001, release_trigger=go+26.))
    plan = root/'plan.csv'
    fields = ['time', 'axis', 'position', 'velocity', 'kp', 'kd', 'torque']
    commands = []
    with plan.open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for i in range(13001):
            target = loader.profile.target_at(i, 52950, .3)
            row = {k:target[k] for k in fields[2:]}
            writer.writerow(dict(row, time=i/500., axis=3))
            commands.append(dict(row, phase='plan', source='fixture_C', sample_elapsed=i/500.))
    command_ref = write('commands.jsonl', commands, True)
    parameters = dict(stiffness=20., local_damping=.8, coupling_damping=.35)
    parent = write('result.json', dict(actual_parameters=dict(parameters, timing_trace_file='fixture.csv')))
    restore_audit = write('restore-audit.json', dict(passed=True, all_ABC_actual_disabled=True))
    restore = write('restored.json', dict(completed=True, no_enable_requested=True, motion_admitted=False, raw_audit=restore_audit))
    spec = dict(schema=1, kind='active' if active else 'passive', id=root.name, source_summary=source,
                parent_result=parent, restoration_binding=restore, source_plan=ref(plan), commands=command_ref,
                wire=[dict(format='json', file=wire)])
    audit = dict(evidence=[wire, source, parent, command_ref], source_plan=ref(plan))
    if active:
        spec.update(feedback=write('feedback.jsonl', typed, True), output=write('output.jsonl', observations, True),
                    parameters=write('parameters.json', parameters))
        audit['evidence'] += [spec['feedback'], spec['output']]
        audit.update(protocol_passed=True, original_execution_complete=True, normal_interval_qualified=True)
    else:
        spec['recording'] = write('recording/records.jsonl',
            [dict(kind='feedback', axis=x['axis'], value=x) for x in typed]+
            [dict(kind='output_position_observation', axis=x['axis'], value=x) for x in observations], True)
        spec['task_spec'] = write('task.json', dict(plan=ref(plan), c_source='fixture_C'))
        audit.update(normal_protocol_passed=True, roles={r:dict(protocol_success=True) for r in ('parent', 'monitor')},
                     source_config=spec['task_spec'])
    spec['physical_audit'] = write('audit.json', audit)
    if active:
        replay_input = write('replay-input.json', dict(actual=spec['physical_audit']))
        spec['controller_replay'] = write('replay.json', dict(passed=True, actual_inputs=replay_input,
                                                        parameters=spec['parameters']))
        spec['following'] = write('following.json', dict(passed=True, raw_audit=spec['physical_audit']))
    return spec


class CaptureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix='burden-capture-software-')
        root = Path(cls.tmp.name)
        cls.a = fixture(root/'active', True)
        cls.p = fixture(root/'passive', False)
        cls.active = loader.load_capture(cls.a)
        cls.passive = loader.load_capture(cls.p)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_complete_file_entry_and_pair(self):
        self.assertTrue(all(self.active['evidence'].values()))
        self.assertTrue(all(self.passive['evidence'].values()))
        r = measure.assess_pair(self.active, self.passive, matching_assess=matching.assess)
        self.assertTrue(r['passed'], str(r))
        self.assertFalse(r['lightness_qualified'])

    def test_changed_evidence_hash_is_rejected(self):
        s = copy.deepcopy(self.a)
        s['source_summary']['sha256'] = '0'*64
        with self.assertRaisesRegex(ValueError, 'reference changed'):
            loader.load_capture(s)

    def test_wrong_output_epoch_and_registered_coordinate_are_rejected(self):
        for key, field, delta, message in [('output', 'bus_epoch', 1, 'output81'),
                                          ('feedback', 'position', 25/65535, 'Registered epoch')]:
            with self.subTest(field=field):
                s = copy.deepcopy(self.a)
                rows = loader.records(s[key])
                i = next(i for i, r in enumerate(rows) if
                         (r['rx_steady']*1e-9 if key == 'output' else r['receive_time']) > 101.)
                rows[i][field] += delta
                p = Path(self.tmp.name)/(field+'.jsonl')
                p.write_text(''.join(json.dumps(r)+'\n' for r in rows))
                old, s[key] = s[key], loader.reference(p)
                audit = loader.read(s['physical_audit'])
                audit['evidence'] = [s[key] if x == old else x for x in audit['evidence']]
                ap = Path(self.tmp.name)/(field+'-audit.json');ap.write_text(json.dumps(audit))
                s['physical_audit'] = loader.reference(ap)
                with self.assertRaisesRegex(ValueError, message):
                    loader.load_capture(s)

    def test_replay_for_another_capture_cannot_qualify(self):
        s = copy.deepcopy(self.a)
        p = Path(self.tmp.name)/'wrong-replay.json'
        d = loader.read(s['controller_replay'])
        i = Path(self.tmp.name)/'wrong-input.json';i.write_text(json.dumps(dict(actual=self.p['physical_audit'])))
        d['actual_inputs'] = loader.reference(i);p.write_text(json.dumps(d));s['controller_replay'] = loader.reference(p)
        self.assertFalse(loader.load_capture(s)['evidence']['controller_replay_or_passive_firewall'])


if __name__ == '__main__':
    unittest.main()
