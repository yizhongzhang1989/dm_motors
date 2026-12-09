"""Explicit new-pair policy: valid measurement plus independently restored pose.

The original passive origin and all burden windows/limits are retained. Old
profiles still use their original admission policy. No hardware is accessed.
"""
import math
import hashlib
from pathlib import Path
from unloaded_runtime_context import read, checked

POLICY = 'original_passive_pose_after_independent_preparation_v1'
PROFILE_ID = 'bounded_p246_to_p82_free_start_reverse26_v1'
BIN = 25/65535


def reference(path):
    p = Path(path).resolve()
    return dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def require(value, message):
    if not value:
        raise ValueError(message)


def original_references(baseline):
    return {a: baseline['pose_return']['axes'][a]['initial_native_median'] for a in ('1', '3')}


def verify_measurement(baseline_ref, cohort_ref):
    b, cohort = read(baseline_ref), read(cohort_ref)
    require(b.get('baseline_eligible') is True and b.get('whole_trace_free') is True
            and bool(b.get('evidence')) and all(b['evidence'].values()) and b['profile_id'] == PROFILE_ID,
            'Complete eligible original passive measurement required')
    descriptor = read(b['descriptor'])
    require(descriptor['kind'] == 'passive' and not descriptor.get('retrospective_diagnostic_only')
            and not descriptor.get('software_fixture') and not cohort.get('software_fixture'),
            'Historical diagnostic or software passive data cannot admit a new pair')
    require(cohort['boot_id'] == Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
            'Passive cohort belongs to another boot')
    created = cohort['created_monotonic']
    summary = read(descriptor['source_summary'])
    require(type(created) in (float, int) and math.isfinite(created) and created < summary['started']
            and summary['success'] is True, 'Passive capture predates the prospective cohort')
    require(b['source'] == cohort['baseline_scorer'] and b['current_binding'] == descriptor['restoration_binding'],
            'Passive score implementation or restored core differs')
    checked(cohort['baseline_scorer'])
    for key in ('physical_audit', 'source_summary', 'parent_result', 'restoration_binding',
                'source_plan', 'commands', 'recording', 'task_spec', 'source_projection'):
        checked(descriptor[key])
    require(all(type(v) in (int, float) and math.isfinite(v) for v in original_references(b).values()),
            'Nonfinite original passive reference')
    return b, cohort


def verify_pose(initial, originals):
    result = {}
    for axis, port in (('1', '8081'), ('3', '8088')):
        s = initial['snapshot'][port]['state']
        q, origin = s['native_position'], originals[axis]
        require(type(q) in (float, int) and math.isfinite(q) and math.isfinite(origin),
                'Actual and original native pose must be finite')
        require(s['phase'] == s['status'] == 0 and not s['target_active'] and not s['active_source'],
                'Actual prepared A/C pose is not disabled/source-free')
        error = q-origin
        require(abs(error) <= 2*BIN+1e-12, 'Actual disabled pose differs from original passive reference')
        result[axis] = dict(initial_native=origin, current_native=q, error_rad=error, limit_rad=2*BIN)
    return result


def verify(initial, profile, current_binding):
    provenance = profile['provenance']
    require(profile['profile_id'] == PROFILE_ID and profile['role'] == 'active'
            and provenance.get('entry_policy') == POLICY and not provenance.get('software_fixture'),
            'Explicit original-reference preparation policy required')
    baseline_ref, cohort_ref = provenance['passive'], provenance['paired_cohort']
    baseline, cohort = verify_measurement(baseline_ref, cohort_ref)
    prepared_ref = provenance['pose_preparation']
    prepared = read(prepared_ref)
    require(prepared.get('passed') is True and prepared.get('physical_preparation_qualified') is True
            and prepared.get('software_fixture') is False and prepared.get('policy') == POLICY,
            'Actual independently qualified pose preparation required')
    require(prepared['passive_baseline'] == baseline_ref and prepared['cohort'] == cohort_ref
            and prepared['original_native'] == original_references(baseline),
            'Preparation used another passive capture or replaced its origin')
    require(prepared['entry_policy_sha256'] == reference(__file__)['sha256'], 'Prepared pair uses another entry policy')
    require(prepared['source'] == cohort['pose_preparation_finisher'], 'Prepared pair uses another finalizer')
    checked(cohort['pose_preparation_finisher'])
    for key in ('raw_audit', 'source_review', 'source_summary', 'runtime_profile', 'parent_config',
                'root_result', 'outer_stop', 'restoration', 'restoration_checks', 'fresh'):
        checked(prepared[key])
    raw = read(prepared['raw_audit'])
    require(raw.get('passed') is True and raw['source'] == cohort['pose_raw_auditor']
            and raw['source_review'] == prepared['source_review'], 'Independent preparation raw audit differs')
    checked(cohort['pose_raw_auditor'])
    prep_profile = read(prepared['runtime_profile'])
    require(prep_profile['provenance']['passive'] == baseline_ref and prep_profile['original_native'] == prepared['original_native'],
            'Pose profile original reference differs')
    current = read(current_binding)
    require(current.get('completed') is True and current.get('no_enable_requested') is True
            and current.get('recovery_binding') == prepared['restoration'],
            'Active core is not the direct disabled transition from this preparation')
    require(read(current['transition']).get('success') is True, 'Active startup transition failed')
    axes = verify_pose(initial, prepared['original_native'])
    return dict(passed=True, policy=POLICY, baseline=baseline_ref, preparation=prepared_ref,
                current_binding=current_binding, axes=axes, no_fitted_origin_or_time=True,
                measurement_limits_unchanged=True)
