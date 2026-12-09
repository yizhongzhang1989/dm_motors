"""Isolate the native211 balanced diagnostic runtime; never operate motors."""
import csv
import json
from pathlib import Path
import shutil
from ac_independent_actual_audit import ref
from ac_balanced_frequency_profile import target_at, codes_at, validate_plan


def prepare(old, model, dest):
    old, model, dest = map(Path, (old, model, dest))
    parent = json.loads((old/'SOURCE.json').read_text())
    assert all(ref(v['path']) == v for v in parent['files'].values())
    result = json.loads((model/'FULL-RESULT.json').read_text())
    assert result['completed'] and result['all_physical'] and len(result['rows']) == 96
    for axis, name in [(1, 'A'), (3, 'C')]:
        with (model/(name+'-plan.csv')).open() as stream:
            validate_plan(list(csv.DictReader(stream)), axis)
    assert not dest.exists()
    shutil.copytree(old, dest, ignore=shutil.ignore_patterns('__pycache__'))
    (dest/'SOURCE.json').unlink()
    here = Path(__file__).parent
    for name in ['ac_balanced_frequency_profile.py', 'ac_balanced_envelope.py',
                 'ac_balanced_command_audit.py', 'test_ac_balanced_command_audit.py',
                 'ac_critical_source_drain.py', 'test_ac_critical_source_drain.py',
                 'ac_balanced_prepare.py', 'test_ac_balanced_envelope.py']:
        shutil.copyfile(here/name, dest/name)
    for label in ('A', 'C'):
        shutil.copyfile(model/(label+'-plan.csv'), dest/(label+'-plan.csv'))
    # This inherited test validates the previous, different fixed input. Its
    # source/results remain in the parent; the new exact-plan tests replace it.
    (dest/'test_ac_torque_repeat_envelope.py').unlink()
    changes = []

    def edit(name, replacements):
        path = dest/name
        text = path.read_text()
        for before, after in replacements:
            assert text.count(before) == 1, (name, before[:100], text.count(before))
            text = text.replace(before, after)
        path.write_text(text)
        changes.append(name)

    edit('ac_independent_proof.py', [
        ('AXES = (1, 2, 3)', 'from ac_balanced_envelope import (a_target_allowed, phase_allowed, target_phase_allowed,\n    a_zero_witness, BASE_A)\n\nAXES = (1, 2, 3)'),
        ('kd=819.5*5/4095, torque=2050.5*20/4095-10)', 'kd=409.5*5/4095, torque=2049.5*20/4095-10)'),
        ('A_CODES = (32767, 2047, 0, 819, 2050)', 'A_CODES = (32767, 2047, 0, 409, 2049)'),
        ("and all(row['target'][k] == v for k, v in A_TARGET.items()), 'Invalid A target/sequence')",
         "and a_target_allowed(row['target']), 'Invalid A target/sequence')"),
        ('        published = now-age*1e-9', "        published = now-age*1e-9\n        require(target_phase_allowed(1, row['target'], self.start, published),\n                'A target outside fixed preload phase')"),
        ('            require(codes == A_CODES or startup_zero,', '            allowed = phase_allowed(1, codes, self.start, stamp, raw=True)\n            require(allowed or startup_zero,'),
        ('            if codes == A_CODES:', '            if allowed:'),
        ('        self.first_fd, self.previous = {}, {}', '        self.first_fd, self.previous = {}, {}\n        self.preload_zero_witness = None'),
        ('            self.c26.wire(frame, now)', '''            self.c26.wire(frame, now)
            if self.c26.neutral_first is not None:
                if self.preload_zero_witness is None:
                    self.preload_zero_witness = a_zero_witness(self.wire[1], self.c26.neutral_first)
                if axis == 1 and raw not in (FD, FC):
                    require(tuple(codes) == BASE_A, 'A preload returned after C zero')'''),
        ('        return dict(failure=self.failure, armed=self.armed, emergency=self.emergency, finished=self.finished,',
         '        return dict(failure=self.failure, armed=self.armed, emergency=self.emergency, finished=self.finished,\n                    preload_zero_witness=copy.deepcopy(self.preload_zero_witness),'),
    ])
    base = (dest/'c26_base.py').read_text()
    old_first = next(line for line in base.splitlines() if line.startswith('FIRST = '))
    edit('c26_base.py', [
        ('from ac_torque_repeat_envelope import wire_allowed, target_allowed',
         'from ac_balanced_envelope import wire_allowed, target_allowed, phase_allowed, target_phase_allowed\nfrom ac_independent_exchange import source_clock'),
        (old_first, 'FIRST = '+repr(target_at(3, 0))),
        ('FIRST_CODES = (53586, 2047, 328, 128, 2047)', 'FIRST_CODES = '+repr(codes_at(3, 0))),
        ('target_allowed(target,53586)', 'target_allowed(target,54254)'),
        ('wire_allowed(codes,53586)', 'wire_allowed(codes,54254)'),
        ("        sequence = row['sequence']", "        if not target_phase_allowed(3, target, self.plan_started, source_clock(row, now)):\n            self.fail('C target outside fixed tone phase');return\n        sequence = row['sequence']"),
        ("        if abs(decoded[4]) > .75:", "        if raw != ZERO and not phase_allowed(3, codes, self.plan_started, stamp, raw=True):\n            self.fail('C raw tuple outside fixed tone phase');return\n        if abs(decoded[4]) > .75:"),
    ])
    edit('ac_independent_actual_audit.py', [
        ('codes==(32767,2047,0,819,2050)', 'codes==(32767,2047,0,409,2049)'),
        ('    protocol=None', "    fixed_input=None\n    if parent['completed']:\n        from ac_balanced_command_audit import audit as audit_input\n        fixed_input=audit_input(trial,c,wire)\n    protocol=None"),
        ('        normal_protocol=protocol,', '        normal_protocol=protocol,fixed_input=fixed_input,'),
    ])
    edit('ac_independent_io.py', [
        ('    def pump(self, strict=True):', '''    def drain_critical_source(self):
        end = self.proof.c26.plan_end
        active = (end is not None and time.monotonic() >= end-.020
                  and self.proof.c26.fd_wire is None and self.proof.emergency is None)
        self.critical_source.drain(active)

    def pump(self, strict=True):'''),
        ('        self.raw_acquired = {}', '        from ac_critical_source_drain import CriticalSourceDrain\n        self.critical_source = CriticalSourceDrain()\n        self.raw_acquired = {}'),
        ('                self.subs.append((n,sub));self.subscription_groups[k].append((sub,callback))',
         "                self.subs.append((n,sub));self.subscription_groups[k].append((sub,callback))\n                if axis == 3 and method in ('control','reply'):\n                    self.critical_source.add(sub,callback)"),
        ("        try:\n            for k in ('rx','tx'):\n                def receive_raw", "        try:\n            self.drain_critical_source()\n            for k in ('rx','tx'):\n                def receive_raw"),
        ("            for k in ('source','main','native'):\n                start=time.monotonic()", "            for k in ('source','main','native'):\n                self.drain_critical_source()\n                start=time.monotonic()"),
        ("            now=time.monotonic()\n            self.proof.dispatch('tick',now)", "            self.drain_critical_source()\n            now=time.monotonic()\n            self.proof.dispatch('tick',now)"),
        ('self.closure=dict(raw=raw,errors=errors,closing_capture=closing_capture,drain_stats=self.drain_stats,raw_acquired=self.raw_acquired,',
         'self.closure=dict(raw=raw,errors=errors,closing_capture=closing_capture,drain_stats=self.drain_stats,raw_acquired=self.raw_acquired,critical_source_drain=self.critical_source.report(),'),
    ])
    edit('ac_independent_monitor.py', [
        ("    for name in ('ac_independent_proof.py','ac_independent_exchange.py','ac_independent_binding.py',",
         "    for name in ('ac_balanced_frequency_profile.py','ac_balanced_envelope.py','ac_balanced_command_audit.py',\n                 'ac_critical_source_drain.py','ac_independent_proof.py','ac_independent_exchange.py','ac_independent_binding.py',"),
    ])
    edit('ac_independent_replay.py', [
        ('import copy\n', 'import copy\nimport math\nfrom ac_balanced_frequency_profile import target_at, codes_at\n'),
        ("c['origins']={'1':6.458,'2':-334.435,'3':FIRST['position']}", "c['origins']={'1':5.986912727355957,'2':-334.23905280663223,'3':FIRST['position']}"),
        ("        row=target(seq,t,source);row['target']=dict(self.values[a])", '''        start = self.proofs[0].a.start if a == 1 else self.proofs[0].c26.plan_started
        if start is not None:
            index = max(0, min(15750 if a == 1 else 13000, math.floor((t-start)*500)))
            self.values[a] = target_at(a, index)
            self.frames[a] = encode(codes_at(a, index))
        row=target(seq,t,source);row['target']=dict(self.values[a])'''),
    ])
    edit('ac_independent_private_full.py', [
        ("c['a_source']='identify_private_A_93';c['c_source']='identify_private_C_93'", "c['a_source']='identify_private_A_126';c['c_source']='identify_private_C_126'"),
        ("c['origins']={'1':6.2406206130981445,'2':-334.4351312380084,'3':FIRST['position']}", "c['origins']={'1':5.986912727355957,'2':-334.23905280663223,'3':FIRST['position']}"),
        ("a=w/'session100-A-stream-build001'", "a=w/'session125-A-balanced-stream-build001'"),
        ("session='private_full_93'", "session='private_full_126'"),
        ('    active_since=active_notice=injected=None', '    active_since=active_notice=injected=None\n    active_notice_targets=None'),
        ('            if active_since is not None and active_notice is None and now-active_since>=.75:',
         "            if (active_since is not None and active_notice is None and now-active_since>=25.45\n                    and data[3]['active'] and data[3]['target']['torque'] != 0):"),
        ("                print(json.dumps(dict(type='ACTIVE',time=now)),flush=True)",
         "                active_notice_targets={str(a):copy.deepcopy(data[a]['target'])for a in (1,3)}\n                print(json.dumps(dict(type='ACTIVE',time=now,targets=active_notice_targets)),flush=True)"),
        ("                    injected=dict(type=fault,time=now)", "                    injected=dict(type=fault,time=now,targets=active_notice_targets)"),
        ("scope='Fake positions with 0.2 rad/s kinematic slew; real producer/parent/monitor/recorder process protocol only.')",
         "scope='Fake positions with 0.2 rad/s kinematic slew; real producer/parent/monitor/recorder process protocol only. Active faults occur during the67Hz tone with A preload; no mechanical safety claim.')"),
    ])
    report = dict(parent=ref(old/'SOURCE.json'), model=ref(model/'FULL-RESULT.json'),
                  preparation_source=ref(__file__), changes=changes,
                  plans={a: ref(dest/(a+'-plan.csv')) for a in ('A', 'C')},
                  scope='Frozen balanced native211 diagnostic only. Original stop/feedback/physical limits retained; added phase envelope and A baseline raw witness at C zero. Exact timed command audit and private transport pending.',
                  hardware_admission=False, files={p.name: ref(p) for p in dest.iterdir() if p.is_file()})
    (dest/'SOURCE.json').write_text(json.dumps(report, indent=2)+'\n')
    return report
