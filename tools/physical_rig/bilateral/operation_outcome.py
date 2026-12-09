"""Public outcome and current-result aliases, without performance qualification."""
from current_operating_request import read


def summarize(result_reference):
    result = read(result_reference)
    outcome = result['outcome']
    if outcome not in ('completed', 'cancelled', 'failed'):
        raise ValueError('Unknown terminal operation outcome')
    if (result['operation_completed'] is not (outcome == 'completed')
            or result['restoration_confirmed'] is not True
            or result['all_axes_disabled'] is not True):
        raise ValueError('Inconsistent operation outcome or unconfirmed restoration')
    return dict(result=result_reference, outcome=outcome,
                operation_completed=result['operation_completed'],
                restoration_confirmed=True, all_axes_disabled=True,
                physical_calls=result['physical_calls'], main_calls=result['main_calls'],
                exit_status={'completed': 0, 'failed': 1, 'cancelled': 130}[outcome],
                full_usability_qualified=False)


def state_updates(result_reference, trial):
    summary = summarize(result_reference)
    result = read(result_reference)
    updates = dict(current_operation_summary=summary,
                   current_operation_result_reporting_issue_unresolved=False)
    # A pre-start refusal or cancellation must not invent a new physical trial.
    # The sequence's actual reservations/counters remain authoritative for B moves.
    if result['main_calls'] == 1:
        normal = summary['operation_completed']
        updates.update(latest_trial=trial, latest_trial_passed=normal,
            latest_physical_trial=trial, latest_physical_attempt=trial,
            latest_physical_review=result_reference,
            latest_physical_protocol_passed=normal,
            latest_physical_workflow_passed=normal,
            latest_physical_workflow_scope='Original finite operation outcome; automatic restoration independently confirmed.',
            latest_physical_performance_passed=None,
            latest_physical_performance_scope='Terminal closure does not award performance qualification; inspect case scoring and retained acceptance ledger.',
            latest_physical_normal_cycle_credit=False,
            latest_physical_operator_STOP_passed=None,
            latest_terminal_handling_passed=True)
        if summary['outcome'] == 'failed':
            updates.update(latest_failed_trial=trial, latest_failed_trial_review=result_reference,
                           latest_physical_failure_review=result_reference)
    return updates
