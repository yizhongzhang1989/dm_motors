"""Read-only causal review for a forged target rejected inside its callback.

The monitor's terminal stamp is the callback entry, not its later decision.
Require the exact victim, first failure, post-injection acquire clock and
independently recorded STOP frames. This does not replace the original tails,
retirement, process cleanup or source/recorder verification.
"""
import math


def review_forged_target(monitor, receipt, recorded_target, raw_fd_ns, expected_source):
    checks = {}
    try:
        c26 = monitor['C26']
        injection = c26['withdrawal_private_fault']
        hit = injection['hit']
        bridge = c26['withdrawal_exact_evidence']
        proof = bridge['live']
        pending = bridge['pending_receipt_evidence']
        diagnostic = monitor['c_target_failure']
        target = diagnostic['target']
        entry = diagnostic['callback_time']
        acquired = proof['last_observed_clock']
        failure = 'Withdrawal exact evidence: Receipt/target observation mismatch'
        checks['selected_injection'] = (injection['mode'] == 'forged_target'
            and injection['role'] == 'independent_monitor' and injection['injection_reached'] is True)
        checks['exact_victim'] = (receipt['state'] == 2 and receipt['revision'] == 5
            and receipt['sequence'] == hit['sequence'] == proof['first_sequence']+5
            == pending['sequence'] == target['sequence'] == recorded_target['sequence']
            == bridge['last_target_clock']['sequence'])
        checks['source_identity'] = (target['client_id'] == recorded_target['client_id'] == expected_source
            and target['request_id'] == target['sequence']
            and recorded_target['request_id'] == target['sequence'])
        checks['unchanged_actual_publication'] = all(
            receipt[k] == target['target'][k] == recorded_target['target'][k]
            for k in ('position', 'velocity', 'kp', 'kd'))
        checks['exact_view_mutation'] = (hit['real_velocity'] == receipt['velocity']
            and hit['view_velocity'] == hit['real_velocity']+.01)
        checks['unaccepted_victim'] = (proof['receipts'] == 5 and proof['pending'] is True
            and pending['raw_present'] is True and pending['target_present'] is True
            and pending['frame_ns'] == receipt['frame_ns'])
        checks['first_callback_failure'] = (diagnostic['axis'] == 3
            and diagnostic['fd_fence'] is None and diagnostic['reason'] == c26['failure'] == failure
            and monitor['failure']['reason'] == 'C26 evidence: '+failure
            and proof['failure'] == bridge['failure'] == 'Receipt/target observation mismatch')
        checks['callback_stamp_semantics'] = (entry == diagnostic['stopped_at']
            == monitor['stop_requested'] == monitor['failure']['time']
            == bridge['last_target_clock']['observed'] == pending['target_observed'])
        stamps = [entry, hit['at'], acquired, receipt['publish_before'], receipt['publish_after'],
                  pending['deadline'], *[raw_fd_ns[str(a)]*1e-9 for a in (1, 2, 3)]]
        checks['finite_clocks'] = all(type(x) in (int, float) and math.isfinite(x) and x > 0 for x in stamps)
        checks['causal_acquisition'] = (receipt['publish_before'] <= receipt['publish_after'] <= entry
            <= hit['at'] <= acquired < pending['deadline'])
        checks['independent_stop_after_injection_and_acquire'] = all(
            type(raw_fd_ns[str(a)]) is int and acquired < raw_fd_ns[str(a)]*1e-9
            == monitor['disabled_proof']['axes'][str(a)]['fd'] for a in (1, 2, 3))
        return dict(passed=all(checks.values()), checks=checks,
            callback_entry=entry, injection_at=hit['at'], acquire_before_rejection=acquired,
            raw_fd_ns=dict(raw_fd_ns),
            scope='Same-callback injection precedes exact rejection and independent FD; no exact decision-time or STOP-latency guarantee')
    except (KeyError, TypeError, ValueError, OverflowError) as error:
        return dict(passed=False, checks=checks, error=repr(error), scope='Incomplete or malformed causal evidence rejected')
