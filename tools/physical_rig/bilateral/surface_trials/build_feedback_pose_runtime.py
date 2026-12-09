"""Derive the C-only parent/monitor from the qualified passive runtime.

Explicit changes select the seven-second preparation, advance arrival notice,
and retained early-neutral completion proof. The broker registration remains
26 seconds. This builder does not grant hardware admission.
"""
import ast
from pathlib import Path
import shutil
from build_unloaded_runtime import reference as ref
from build_bounded_unloaded_return_source import replace_one as replace
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked


def build(*, original, early_helpers, source_bundle, output):
    original, early_helpers, output = map(Path, (original, early_helpers, output))
    bundle = read(source_bundle)
    if bundle.get('source_component_qualified') is not True:
        raise ValueError('Qualified source interface required')
    checked(bundle['source_binary'])
    dest = output/'passive/supervisor'
    dest.mkdir(parents=True)
    inputs = []
    for p in sorted((original/'passive/supervisor').rglob('*.py')):
        if '__pycache__' in p.parts:
            continue
        target = dest/p.relative_to(original/'passive/supervisor')
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(p, target)
        inputs.append(ref(p))
    root = Path(__file__).parent
    for name in ('feedback_pose_runtime_context.py', 'feedback_pose_release.py', 'feedback_pose_envelope.py', 'feedback_pose_geometry.py', 'feedback_pose_observation.py'):
        shutil.copyfile(root/name, dest/name)
        inputs.append(ref(root/name))
    (dest/'ab_torque120dwell_envelope.py').write_text('from feedback_pose_envelope import *\n')
    (dest/'passive_current_input_p82_cycle26.py').write_text('from feedback_pose_geometry import *\n')
    (dest/'fixed_passive_release.py').write_text('from feedback_pose_release import *\n')
    shutil.copyfile(root/'feedback_pose_plan_preflight.py', dest/'source_plan_preflight.py')
    inputs.append(ref(root/'feedback_pose_plan_preflight.py'))
    (dest/'unloaded_observation_timing.py').write_text('from feedback_pose_observation import next_session_duration, verify_initial_coverage\n')
    path = dest/'unloaded_runtime_context.py'
    path.write_text(path.read_text()+'\n# Explicit separate preparation profile; no measurement policy changes.\nfrom feedback_pose_runtime_context import profile\n')

    # Preserve exact early completion/cancellation lineage. Select the advance
    # notice's endpoint only after each observer verifies its own raw arrival.
    for name in ('original_fixed_c_endpoint_proof.py', 'fixed_c_endpoint_proof.py'):
        shutil.copyfile(early_helpers/name, dest/name)
        inputs.append(ref(early_helpers/name))
    path = dest/'fixed_c_endpoint_proof.py'
    text = path.read_text()
    text = replace(text, 'r.start_ns+25_500_000_000<=e<r.start_ns+25_900_000_000 or not e<=n<=e+4_000_000',
                   'r.start_ns+1_500_000_000<=e<r.start_ns+7_000_000_000 or not e-1_000_000_000<=n<=e-980_000_000')
    text = replace(text, 'r.start_ns+25_500_000_000<=sent<=observed_ns<r.start_ns+25_900_000_000+self.limit_ns',
                   'r.start_ns+1_500_000_000<=sent<=observed_ns<r.start_ns+7_000_000_000+self.limit_ns')
    text = replace(text, 'r.start_ns+25_500_000_000<=submitted<=selected<=begin<=raw<=end<=observed<r.start_ns+25_900_000_000+self.limit_ns',
                   'r.start_ns+1_500_000_000<=submitted<=selected<=begin<=raw<=end<=observed<r.start_ns+7_000_000_000+self.limit_ns')
    path.write_text(text)

    path = dest/'c26_contract.py'
    path.write_text(path.read_text()+'''
from feedback_pose_release import RawArrival,TargetLifecycle
from feedback_pose_runtime_context import profile as pose_profile
_RetainedProof = C26Proof
class C26Proof(_RetainedProof):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.pose_arrival=RawArrival({int(a):p for a,p in pose_profile()['original_native'].items()})
        self.pose_targets=TargetLifecycle()

    def target(self,axis,row,now):
        super().target(axis,row,now)
        if axis==3 and not self.failure:
            try:self.pose_targets.observe(row,self.binding)
            except ValueError as error:self.fail(str(error))

    def accept_pose_notice(self,event,now):
        if self.binding is None or self.endpoint_witness is None or self.failure:
            raise ValueError('Pose unload notice before healthy registered START')
        result=self.binding.accept(event,now,history=self.pose_arrival,source=self.sources[3],epoch=self.bus_epoch)
        self.endpoint_witness.select(event['endpoint'],now)
        return result

    def report(self):
        result=super().report()
        result['pose_live_target_lifecycle']=dict(checked=self.pose_targets.checked,
            unloading=self.pose_targets.unloading,last_sequence=self.pose_targets.sequence,
            original_native={str(a):p for a,p in self.pose_arrival.origins.items()})
        return result
''')
    path = dest/'c26_base.py'
    text = path.read_text().replace('PHASES = (0.,1.,8.,12.,14.,18.,18.5,26.)', 'PHASES = (0.,.5,1.,6.,7.)')
    path.write_text(text)
    # Base FD guard remains <=26.190 as a redundant ceiling; the retained
    # derived proof enforces the tighter event+190ms bound on every FD.

    path = dest/'passive_reference_contract.py'
    text = path.read_text()
    text = replace(text, 'WINDOWS = PASSIVE_OBSERVATION_WINDOWS', 'from feedback_pose_observation import WINDOWS')
    text = replace(text, '        self.schedule = None', '        self.schedule = None\n        self.pose_endpoint = None')
    text = replace(text, '    def permit_operation(', '''    def bind_pose_endpoint(self,event):
        require(self.go is not None and self.pose_endpoint is None and event['started']==self.go
                and self.go+.5<=event['unload_start']<self.go+6.
                and event['endpoint']==event['unload_start']+1., 'Invalid pose endpoint')
        self.pose_endpoint=event['endpoint']

    def endpoint(self):
        return self.go+7. if self.pose_endpoint is None else self.pose_endpoint

    def permit_operation(''')
    text = text.replace('self.go+26.004', 'self.endpoint()+.004').replace('self.go+26.190', 'self.endpoint()+.190').replace('self.go+26', 'self.endpoint()')
    # An early zero is accepted only after the independent arrival notice.
    text = replace(text, 'self.go is not None and self.endpoint() <= now', 'self.go is not None and self.pose_endpoint is not None and self.endpoint() <= now') if 'self.go is not None and self.endpoint() <= now' in text else text
    text = replace(text, "if now>self.endpoint()+.004:require(self.first_zero is not None, 'Normal source withdrawal missing')",
                   "if now>=self.go+6.:require(self.pose_endpoint is not None, 'Pose arrival timeout')\n            if now>self.endpoint()+.004:require(self.first_zero is not None, 'Normal source withdrawal missing')")
    path.write_text(text)

    path = dest/'passive_reference_proof.py'
    text = path.read_text()
    text = replace(text, '    def rx(self, frame, now):\n', '''    def rx(self, frame, now):
        if (self.armed is not None and self.emergency is None and self.retirement.started is None):
            self.c26.pose_arrival.observe(frame,now)
''')
    text = replace(text, "        elif kind.startswith('C_'):", '''        elif kind=='POSE_UNLOAD':
            require(self.armed is not None,'Pose notice before ARM')
            self.c26.accept_pose_notice(metadata,now)
            self.gate.bind_pose_endpoint(metadata)
        elif kind.startswith('C_'):''')
    path.write_text(text)

    path = dest/'passive_reference_parent.py'
    text = path.read_text()
    text = replace(text, "        children['source']=Child(", '''        # Both independent raw captures and the recorder must exist before the
        # source can collect even its disabled discovery feedback history.
        wait(lambda:'READY'in events and children['recorder'].milestone('READY')
             and p.fresh_all(time.monotonic()) and obs.io_ready(time.monotonic()),p.created+6.)
        children['source']=Child(''')
    text = replace(text, "'--required-target-readers','4','--bounded-unloaded-return','1','--guard-epoch'",
        "'--required-target-readers','4','--feedback-pose-preparation','1','--pose-a-token',str(c['A_token']),"
        "'--pose-trace',str(out/'pose.trace'),'--pose-original-a',str(c['original_native']['1']),"
        "'--pose-original-c',str(c['original_native']['3']),'--guard-epoch'")
    text = replace(text, "ready['duration']==26.", "ready['duration']==7.")
    text = replace(text, "scheduled['endpoint_ns']==registration['endpoint_ns']",
                   "scheduled['endpoint_ns']==start_ns+7000000000 and scheduled['broker_fallback_endpoint_ns']==registration['endpoint_ns']")
    text = replace(text, '        next_window=1', '        next_window=1\n        pose_notice_bound=False')
    text = replace(text, '            pump();now=time.monotonic()', '''            pump();now=time.monotonic()
            notice=source.milestone('POSE_UNLOAD')
            if notice is not None and not pose_notice_bound:
                phase('POSE_UNLOAD',notice['unload_start']+.020,notice)
                pose_notice_bound=True''')
    for old, new in [('p.gate.go+26.190','p.c26.plan_end+.190'), ('p.gate.go+26.240','p.c26.plan_end+.240'),
                     ('p.gate.go+26.260','p.c26.plan_end+.260'), ('p.gate.go+29.5','p.c26.plan_end+3.5'),
                     ('p.gate.go+29.','p.c26.plan_end+3.'), ('p.gate.go+33.','p.c26.plan_end+7.')]:
        text = text.replace(old, new)
    path.write_text(text)

    path = dest/'passive_reference_monitor.py'
    text = path.read_text().replace("'current_passive_A_C26_reference_v2'", "'feedback_pose_prepare7_v1'")
    text = replace(text, "c['source_duration']==26.", "c['source_duration']==7.")
    text = replace(text, "    require('LD_PRELOAD' not in os.environ", '''    from feedback_pose_runtime_context import profile as pose_profile
    p=pose_profile()
    from unloaded_runtime_context import read
    require(c['runtime_profile']==dict(path=os.environ['DM_UNLOADED_PROFILE'],sha256=os.environ['DM_UNLOADED_PROFILE_SHA256'])
            and c['original_native']==p['original_native'] and c['source_binary']==read(p['source_bundle'])['source_binary'],
            'Parent/profile/source pose binding differs')
    require(c['A_token']==next(x['token'] for x in c['bus_identity']['clients'] if x['axis']==1),
            'Pose A route differs from bound broker identity')
    require('LD_PRELOAD' not in os.environ''')
    path.write_text(text)
    path = dest/'physical_passive_scope.py'
    text = path.read_text()
    text = replace(text, '    environment()\n', '''    environment()
    from feedback_pose_runtime_context import profile as pose_profile
    p=pose_profile()
    require(not p['provenance'].get('software_fixture'),'Software pose profile cannot access hardware')
    from pose_prepared_pair_entry import verify_measurement
    verify_measurement(p['provenance']['passive'],p['provenance']['paired_cohort'])
''')
    text = replace(text, "    legacy=f['snapshot']['8084']['state'];", '''    for a,port in [('1','8081'),('3','8088')]:
        require(abs(f['snapshot'][port]['state']['native_position']-p['original_native'][a])<=.02,
                'Pose preparation entry exceeds original20mrad correction range')
    legacy=f['snapshot']['8084']['state'];''')
    path.write_text(text)
    shutil.copyfile(root/'pose_prepared_pair_entry.py', dest/'pose_prepared_pair_entry.py')
    inputs.append(ref(root/'pose_prepared_pair_entry.py'))
    path = dest/'passive_plan_admission.py'
    text = path.read_text().replace('rows=13001, duration=26', 'rows=3501, duration=7')
    path.write_text(text)
    differences = []
    for p in sorted(dest.rglob('*.py')):
        ast.parse(p.read_text())
        old = original/'passive/supervisor'/p.relative_to(dest)
        if not old.exists() or old.read_bytes() != p.read_bytes():
            differences.append(dict(before=ref(old) if old.exists() else None, after=ref(p)))
    for name in ('passive_reference_io.py', 'passive_reference_recorder.py', 'trial_contract.py', 'bilateral_lease_retirement.py'):
        if (dest/name).read_bytes() != (original/'passive/supervisor'/name).read_bytes():
            raise ValueError('Retained raw/STOP/retirement body changed')
    return put(output/'BUILD.json', dict(passed=True, builder=ref(__file__), inputs=inputs,
        source_bundle=source_bundle, changes=differences, files=[ref(p) for p in sorted(dest.rglob('*.py'))],
        broker_fallback_seconds=26., maximum_source_seconds=7., numerical_measurement_policy_changed=False,
        raw_stop_retirement_bodies_unchanged=True, full_entry_qualified=False, hardware_admission=False))
