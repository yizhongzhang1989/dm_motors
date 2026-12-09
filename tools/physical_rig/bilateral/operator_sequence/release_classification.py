"""Prospective moving-release scope classification; never edits original scores."""
import math
VERSION='moving_release_functional_and_fine_precision_v1'
BIN=25/65535
ORIGINS={'first_raw_zero','first_raw_disabled_RX'}
CHANNELS={'native','output81'}
AXES={'A','B','relative'}
COMMON={'settling','dwell','terminal_range','median_drift','recovery_interval_excursion'}
FINE='settled_median_range'


def assess(primary):
    release=primary['release']
    if set(release)!=ORIGINS:raise ValueError('Both original complete release origins required')
    context=primary['release_excitation_scope']
    moving=(context['input_moving_release_eligible'] is True and context['all_axis_moving_stress_covered'] is True)
    eligible=primary['normal_protocol_passed'] is True and moving
    observations=[];functional=True;precision=True;original=True
    for origin in sorted(ORIGINS):
        value=release[origin]
        if not math.isfinite(value['origin']):raise ValueError('Finite actual origin required')
        if set(value['scores'])!=CHANNELS:raise ValueError('Both original measurement channels required')
        for channel in sorted(CHANNELS):
            score=value['scores'][channel]
            eligible=eligible and score['eligible'] is True
            if channel=='native':eligible=eligible and score['release_kind']=='moving'
            if set(score['recovery'])!=AXES:raise ValueError('All original recovery axes required')
            original_checks=[]
            for axis in sorted(AXES):
                row=score['recovery'][axis];checks=row['checks'];expected=COMMON|({FINE}if(channel,axis)==('output81','A')else set())
                if set(checks)!=expected or any(type(v)is not bool for v in checks.values()):raise ValueError('Unexpected recovery check schema')
                if row['passed'] is not all(checks.values()):raise ValueError('Original row result contradicts original checks')
                original_checks.extend(checks.values())
                keep={k:v for k,v in checks.items()if k!=FINE}
                functional=functional and all(keep.values())
                detail=dict(origin=origin,channel=channel,axis=axis,functional_checks=keep,original_passed=row['passed'])
                if FINE in checks:
                    metric=row['metrics']['settled_halfsecond_median_range_rad']
                    if not math.isfinite(metric)or metric<0 or checks[FINE] is not(metric<=BIN+1e-12):raise ValueError('Original one-bin precision score inconsistent')
                    precision=precision and checks[FINE]
                    detail['fine_precision']=dict(metric_rad=metric,actual_threshold_rad=BIN,passed=checks[FINE],historical_reported_threshold_rad=row['effective_limits']['settled_halfsecond_median_range_rad'],metadata_discrepancy=row['effective_limits']['settled_halfsecond_median_range_rad']!=BIN)
                observations.append(detail)
            if score['recovery_numerically_passed'] is not all(original_checks):raise ValueError('Original aggregate contradicts checks')
            expected_status=('passed'if all(original_checks)else'failed')if score['eligible']else'ineligible'
            if score['status']!=expected_status:raise ValueError('Original status contradictory')
            original=original and score['status']=='passed'
    cap=primary['absolute_performance_cap']
    numeric_cap=cap['numeric_caps_passed'] is True and all(v is True for v in cap['following_checks'].values())
    numeric_cap=numeric_cap and all(all(v is True for v in row['checks'].values())for row in cap['release'].values())
    eligible=eligible and primary['following']['score']['free_leg_qualified'] is True
    return dict(version=VERSION,eligible=eligible,functional_release_passed=eligible and functional and numeric_cap,
        fine_output_precision_passed=eligible and precision,original_four_release_scores_passed=original,
        original_absolute_numeric_caps_passed=numeric_cap,observations=observations,
        original_scores_modified=False,numerical_thresholds_modified=False,acceptance_aggregation_changed=True,
        original_full_cycle_qualification_overridden=False,new_physical_qualification_credit=0,
        full_cycle_qualified=False,hardware_admission=False,goal_complete=False,
        scope='Component classification only; original source/protocol/approach/held/free/timing/temperature/STOP/restoration still require independent aggregation. Normal moving releases only; not held-contact qualification.')
