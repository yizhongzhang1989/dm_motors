"""Join normal physical preparation, ordinary restoration, and original pose.

No live I/O. The subsequent active entry must still inspect fresh hardware and
prove that its current core was derived directly from this restored core.
"""
from pathlib import Path
from unloaded_runtime_context import read, checked
from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from pose_prepared_pair_entry import POLICY, require, verify_measurement, original_references, verify_pose
import pose_prepared_pair_entry


def finish(*, passive_baseline, cohort, raw_audit, runtime_profile, parent_config,
           root_result, outer_stop, restoration, restoration_checks, fresh, output):
    b, selection = verify_measurement(passive_baseline, cohort)
    raw = read(raw_audit)
    require(raw.get('passed') is True and raw['source'] == selection['pose_raw_auditor'],
            'Selected complete independent raw audit required')
    source_review = read(raw['source_review'])
    summary_ref = source_review['summary']; summary = read(summary_ref)
    p, c, root, stopped = map(read, (runtime_profile, parent_config, root_result, outer_stop))
    require(c.get('hardware_admission') is True and c.get('validation_scope') == 'current_passive_physical0'
            and c['protocol'] == p['profile_id'] == 'feedback_pose_prepare7_v1'
            and c['runtime_profile'] == runtime_profile and not p['provenance'].get('software_fixture'),
            'Actual bound physical preparation required')
    require(p['provenance']['passive'] == passive_baseline and p['provenance']['paired_cohort'] == cohort
            and p['original_native'] == c['original_native'] == original_references(b),
            'Preparation task changed the passive baseline/original reference')
    bundle = read(p['source_bundle'])
    require(c['source_binary'] == bundle['source_binary'] and source_review['bundle'] == bundle
            and summary['source'] == c['c_source'], 'Pose source/replay bundle differs from actual task')
    capture = Path(c['output'])
    require(source_review['summary'] == reference(capture/'producer-summary.json')
            and source_review['commands'] == reference(capture/'commands.jsonl')
            and source_review['trace'] == reference(capture/'pose.trace')
            and raw['recording'] == reference(capture/'recording/records.jsonl')
            and all(raw['roles'][role]['report'] == reference(capture/name)
                    for role, name in (('parent', 'result.json'), ('monitor', 'monitor-result.json'))),
            'Preparation audit belongs to another parent capture')
    require(summary['success'] is True and summary['feedback_pose_preparation'] is True
            and summary['plan'] == c['plan']['path'] and summary['planned_duration'] == 7.
            and summary['static_guard_epoch'] == c['bus_identity']['epoch']
            and {'1': summary['pose_original_a'], '3': summary['pose_original_c']} == p['original_native'],
            'Actual pose source plan, epoch, or original reference differs')
    require(summary['started'] > read(read(b['descriptor'])['source_summary'])['ended'],
            'Pose preparation predates passive measurement')
    require(root['parent_returncode'] == 0 and root['parent_exited'] is True and not root['forced']
            and not root['parent_timed_out'] and root['problem'] is None and root['owned']
            and all(row['exited'] is True for row in root['owned']) and root['runtime_profile'] == runtime_profile,
            'Complete finite outer ownership/exit required')
    require(stopped['passed'] is True and root['outer_stop'] == outer_stop, 'Independent outer STOP differs')
    restored, checks = read(restoration), read(restoration_checks)
    require(restored['completed'] is True and restored['no_enable_requested'] is True
            and checks['passed'] is True and read(restored['transition'])['success'] is True,
            'Ordinary restoration is incomplete')
    recovery_plan = read(checks['plan'])
    execution = read(c['execution_review'])
    require(recovery_plan['task_plan'] == execution['task_spec']
            and read(execution['task_spec']) == {k: v for k, v in c.items() if k != 'execution_review'}
            and execution['recovery_checks'] == restoration_checks,
            'Restoration belongs to another preparation task')
    # The ordinary transition's receipt binds its exact immutable preparation.
    task = read(root['task_configuration'])
    require(restored['recovery_binding'] == root['current_binding'] == task['current_binding']
            and task['runtime_profile'] == runtime_profile and task['output_directory'] == c['output']
            and parent_config == reference(Path(task['task_directory'])/'PARENT-CONFIG.json'),
            'Restoration or owner belongs to another task core/capture')
    spawn = read(root['parent_spawn'])
    require(any(row['pid'] == spawn['pid'] and row['start_ticks'] == spawn['start_ticks']
                and row['exited'] is True for row in root['owned']), 'Launched parent lacks owned exit evidence')
    observed = read(fresh)
    require(observed['checked_at'] > max(read(raw['roles'][role]['report'])['proof']['off']['tail_finished']
                                      for role in ('parent', 'monitor')), 'Fresh pose predates the completed disabled tail')
    axes = verify_pose(observed, original_references(b))
    require(observed['checked_at'] >= restored['after']['checked_at'], 'Pose check predates ordinary restoration')
    for item in (raw_audit, runtime_profile, parent_config, root_result, outer_stop, restoration, restoration_checks, fresh):
        checked(item)
    require(selection['pose_preparation_finisher'] == reference(__file__), 'Unselected preparation finisher')
    return put(output, dict(passed=True, source=reference(__file__), policy=POLICY, physical_preparation_qualified=True, software_fixture=False,
        passive_baseline=passive_baseline, cohort=cohort, original_native=original_references(b), axes=axes,
        entry_policy_sha256=reference(pose_prepared_pair_entry.__file__)['sha256'], raw_audit=raw_audit,
        source_review=raw['source_review'], source_summary=summary_ref, runtime_profile=runtime_profile,
        parent_config=parent_config, root_result=root_result, outer_stop=outer_stop, restoration=restoration,
        restoration_checks=restoration_checks, fresh=fresh, no_fitted_origin_or_time=True,
        hardware_admission=False, lightness_qualified=False, performance_credit=0))
