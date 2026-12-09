"""Cross-capture, stale-core and original-origin regressions; temporary data only.

The positive schema fixture fabricates evidence to exercise joins; it is never
physical qualification and is deleted with the temporary directory.
"""
import copy
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import pose_prepared_pair_entry as entry
import finish_feedback_pose_preparation as finisher


class PreparedPairTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.base = Path(self.temporary.name)
        self.number = 0

    def fixture(self, mutate=lambda name, value: None):
        self.number += 1
        root = self.base/str(self.number); root.mkdir()
        capture = root/'capture'; capture.mkdir(); (capture/'recording').mkdir()
        task = root/'task'; task.mkdir()
        def write(name, value):
            value = copy.deepcopy(value); mutate(name, value)
            p = root/name; p.write_text(json.dumps(value))
            return entry.reference(p)
        origin = {'1': 1., '3': 2.}
        binding = write('task-core.json', {'test_only': True})
        scorer = write('baseline-scorer.json', {'test_only': True})
        auditor = write('raw-auditor.json', {'test_only': True})
        cohort = write('cohort.json', dict(boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
            created_monotonic=1., baseline_scorer=scorer, pose_raw_auditor=auditor,
            pose_preparation_finisher=entry.reference(finisher.__file__)))
        passive_summary = write('passive-summary.json', dict(started=10., ended=36., success=True))
        dummy = write('dummy.json', {'test_only': True})
        descriptor = write('descriptor.json', dict(kind='passive', source_summary=passive_summary,
            restoration_binding=binding, **{key: dummy for key in ('physical_audit', 'source_plan', 'commands',
                'recording', 'task_spec', 'source_projection', 'parent_result')}))
        baseline = write('baseline.json', dict(passed=False, baseline_eligible=True, whole_trace_free=True,
            evidence={'normal': True, 'raw': True}, profile_id=entry.PROFILE_ID, source=scorer,
            descriptor=descriptor, current_binding=binding,
            pose_return=dict(passed=False, axes={a: dict(initial_native_median=q) for a, q in origin.items()})))
        bundle_data = dict(source_binary=dummy)
        bundle = write('bundle.json', bundle_data)
        profile = write('pose-profile.json', dict(profile_id='feedback_pose_prepare7_v1', source_bundle=bundle,
            original_native=origin, provenance=dict(passive=baseline, paired_cohort=cohort)))
        summary = write('capture/producer-summary.json', dict(success=True, feedback_pose_preparation=True,
            plan=dummy['path'], planned_duration=7., static_guard_epoch=45,
            pose_original_a=1., pose_original_c=2., started=37., ended=40., source='selected_C'))
        commands = write('capture/commands.jsonl', {})
        trace = write('capture/pose.trace', {})
        recording = write('capture/recording/records.jsonl', {})
        review = write('source-review.json', dict(summary=summary, commands=commands, trace=trace, bundle=bundle_data))
        roles = {}
        for role, name in [('parent', 'result.json'), ('monitor', 'monitor-result.json')]:
            report = write('capture/'+name, dict(proof=dict(off=dict(tail_finished=43.))))
            roles[role] = dict(report=report)
        raw = write('raw.json', dict(passed=True, source=auditor, source_review=review, roles=roles, recording=recording))
        config_data = dict(hardware_admission=True, validation_scope='current_passive_physical0',
            protocol='feedback_pose_prepare7_v1', runtime_profile=profile, original_native=origin,
            source_binary=dummy, c_source='selected_C', output=str(capture), plan=dummy, bus_identity={'epoch': 45})
        spec = write('task-spec.json', config_data)
        recovery_plan = write('recovery-plan.json', dict(task_plan=spec))
        checks = write('recovery-checks.json', dict(passed=True, plan=recovery_plan))
        execution = write('execution.json', dict(task_spec=spec, recovery_checks=checks))
        config = write('task/PARENT-CONFIG.json', dict(config_data, execution_review=execution))
        task_config = write('task-config.json', dict(current_binding=binding, runtime_profile=profile,
            output_directory=str(capture), task_directory=str(task)))
        stopped = write('stop.json', dict(passed=True))
        spawn = write('spawn.json', dict(pid=17, start_ticks='42'))
        root_result = write('root.json', dict(parent_returncode=0, parent_exited=True, forced=[], parent_timed_out=False,
            problem=None, owned=[dict(pid=17, start_ticks='42', exited=True)], runtime_profile=profile,
            outer_stop=stopped, task_configuration=task_config, current_binding=binding, parent_spawn=spawn))
        transition = write('transition.json', dict(success=True))
        restoration = write('restoration.json', dict(completed=True, no_enable_requested=True, transition=transition,
            recovery_binding=binding, after=dict(checked_at=45.)))
        fresh_data = dict(checked_at=46., snapshot={port:dict(state=dict(native_position=origin[a], phase=0,
            status=0, target_active=False, active_source='')) for a, port in [('1','8081'),('3','8088')]})
        fresh = write('fresh.json', fresh_data)
        kwargs = dict(passive_baseline=baseline, cohort=cohort, raw_audit=raw, runtime_profile=profile,
            parent_config=config, root_result=root_result, outer_stop=stopped, restoration=restoration,
            restoration_checks=checks, fresh=fresh, output=root/'prepared.json')
        return root, kwargs, fresh_data, baseline, cohort, transition

    def prepare(self, mutate=lambda name, value: None):
        root, kwargs, fresh, baseline, cohort, transition = self.fixture(mutate)
        prepared = finisher.finish(**kwargs)
        path = root/'active-core.json'
        path.write_text(json.dumps(dict(completed=True, no_enable_requested=True,
            recovery_binding=kwargs['restoration'], transition=transition)))
        profile = dict(profile_id=entry.PROFILE_ID, role='active', provenance=dict(entry_policy=entry.POLICY,
            passive=baseline, paired_cohort=cohort, pose_preparation=prepared))
        return root, fresh, profile, entry.reference(path)

    def test_measurement_can_be_eligible_when_its_own_return_failed(self):
        _, fresh, profile, binding = self.prepare()
        result = entry.verify(fresh, profile, binding)
        self.assertTrue(result['passed'])
        self.assertEqual(result['axes']['1']['initial_native'], 1.)
        self.assertTrue(result['measurement_limits_unchanged'])

    def test_finish_rejects_another_capture_plan_epoch_origin_or_owner(self):
        cases = [
            ('source-review.json', 'commands', {'path': '/wrong', 'sha256': '0'*64}),
            ('capture/producer-summary.json', 'pose_original_a', 1.+entry.BIN),
            ('capture/producer-summary.json', 'static_guard_epoch', 46),
            ('capture/producer-summary.json', 'plan', '/wrong'),
            ('capture/producer-summary.json', 'started', 35.),
            ('task/PARENT-CONFIG.json', 'source_duration', 8.),
            ('task-config.json', 'output_directory', '/wrong'),
            ('root.json', 'current_binding', {'path': '/wrong', 'sha256': '0'*64}),
            ('spawn.json', 'start_ticks', '43'),
            ('restoration.json', 'recovery_binding', {'path': '/wrong', 'sha256': '0'*64}),
            ('fresh.json', 'checked_at', 44.),
            ('cohort.json', 'pose_preparation_finisher', {'path': '/wrong', 'sha256': '0'*64}),
        ]
        for name, key, value in cases:
            with self.subTest(file=name, field=key):
                def mutate(n, obj):
                    if n == name: obj[key] = value
                _, kwargs, *_ = self.fixture(mutate)
                with self.assertRaises((ValueError, FileNotFoundError)):
                    finisher.finish(**kwargs)

    def test_historical_or_fixture_measurements_cannot_admit(self):
        cases = [('descriptor.json','retrospective_diagnostic_only',True), ('descriptor.json','software_fixture',True),
            ('cohort.json','software_fixture',True), ('cohort.json','boot_id','old'),
            ('cohort.json','created_monotonic',11.), ('baseline.json','baseline_eligible',False)]
        for name, key, value in cases:
            with self.subTest(file=name, field=key):
                def mutate(n, obj):
                    if n == name: obj[key] = value
                _, kwargs, *_ = self.fixture(mutate)
                with self.assertRaises(ValueError): finisher.finish(**kwargs)

    def test_active_entry_rejects_stale_core_or_failed_startup(self):
        root, fresh, profile, binding = self.prepare()
        value = json.loads(Path(binding['path']).read_text())
        for key, changed in [('recovery_binding',profile['provenance']['passive']), ('no_enable_requested',False), ('completed',False)]:
            p = root/('bad-'+key+'.json'); p.write_text(json.dumps(dict(value, **{key: changed})))
            with self.assertRaises(ValueError): entry.verify(fresh, profile, entry.reference(p))
        p = root/'bad-transition.json'; p.write_text(json.dumps({'success':False}));value['transition']=entry.reference(p)
        p = root/'bad-core.json';p.write_text(json.dumps(value))
        with self.assertRaises(ValueError):entry.verify(fresh,profile,entry.reference(p))

    def test_entry_never_fits_origin_and_rejects_changed_evidence(self):
        root, fresh, profile, binding = self.prepare()
        for bins in [-2, 2, 3]:
            value = copy.deepcopy(fresh); value['snapshot']['8081']['state']['native_position'] += bins*entry.BIN
            if abs(bins) <= 2:self.assertTrue(entry.verify(value, profile, binding)['passed'])
            else:
                with self.assertRaises(ValueError):entry.verify(value, profile, binding)
        p = Path(profile['provenance']['pose_preparation']['path']);value=json.loads(p.read_text());value['original_native']['1'] += entry.BIN;p.write_text(json.dumps(value))
        with self.assertRaises(ValueError):entry.verify(fresh,profile,binding)
        profile['provenance']['pose_preparation']=entry.reference(p)
        with self.assertRaisesRegex(ValueError,'replaced its origin'):entry.verify(fresh,profile,binding)

    @unittest.skipUnless(os.environ.get('DM_POSE_TEST_OWNER'), 'Frozen owner path supplied by integration runner')
    def test_selected_owner_routes_new_policy_and_preserves_old_policy(self):
        path = Path(os.environ['DM_POSE_TEST_OWNER'])/'unloaded_task_context.py'
        spec=importlib.util.spec_from_file_location('selected_pose_owner',path);ctx=importlib.util.module_from_spec(spec);spec.loader.exec_module(ctx)
        _, fresh, profile, binding = self.prepare()
        with patch.object(ctx, 'configuration', return_value={'current_binding':binding}):
            self.assertTrue(ctx.verify_paired_baseline(fresh,profile)['passed'])
            old=copy.deepcopy(profile);old['provenance'].pop('entry_policy')
            with self.assertRaisesRegex(ValueError,'unqualified'):ctx.verify_paired_baseline(fresh,old)
            profile['provenance']['entry_policy']='unknown'
            with self.assertRaisesRegex(ValueError,'Unselected'):ctx.verify_paired_baseline(fresh,profile)


if __name__ == '__main__':unittest.main()
