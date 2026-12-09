"""Normal source withdrawal/peer STOP evidence, evaluated after immediate STOP."""
import math

BIN = 25 / 65535
WINDOW = .020
EXPECTED = {
    "State readiness/validity": {"ready", "absolute_position_valid"},
    "Broker readiness": {"ready", "endpoint_ready"},
}

def controls_for(view, client):
    return [v for v in view.get('controls', []) if v.get('source') == client
            and v.get('request') == 2**62 and v.get('kind') == 2
            and v.get('operation') == 10]

def normal_terminal(owner, monitor, source, withdrawal, client):
    result = dict(accepted=False, peer_transition=False, reason='Incomplete normal terminal evidence')
    if not owner or not monitor or not source or not withdrawal:
        return result
    if not (source.get('success') and source.get('reason') == 'positioning_trip'
            and source.get('source') == client and 0 <= source.get('max_gap', 1) < WINDOW
            and 0 < source.get('actual_duration', 31) <= 30
            and withdrawal.get('source') == client
            and withdrawal.get('message_type') == 'MotorRequest'
            and withdrawal.get('operation') == 10 and withdrawal.get('request_id') == 2**62
            and withdrawal.get('phase') == 'neutral'
            and source['ended'] <= withdrawal['monotonic_before'] <= withdrawal['monotonic_after']):
        return result
    for v in [owner, monitor]:
        p = v.get('stop')
        if (v.get('raw_violation') is not None or not p or not p.get('passed')
                or not p.get('observed_settled') or p.get('duration', 0) < 2
                or p.get('recorded_violation') is not None):
            return result
        controls = controls_for(v, client)
        if (len(controls) != 1 or not withdrawal['monotonic_before'] <= p['fence']
                or not withdrawal['monotonic_before'] <= controls[0]['at'] <= p['fence'] + WINDOW):
            return result
    first = min([owner, monitor], key=lambda v: v['stop']['fence'])
    if (controls_for(first, client)[0]['at'] > first['stop']['fence']
            or first['stop']['fence'] - source['ended'] > WINDOW):
        return result
    if owner.get('problem') is None and monitor.get('problem') is None:
        return dict(accepted=True, peer_transition=False, reason='Normal source withdrawal')
    bad = [v for v in [owner, monitor] if v.get('problem') is not None]
    if len(bad) != 1:
        return result
    affected = bad[0]
    peer = monitor if affected is owner else owner
    failure = affected.get('validation_failure')
    if not failure or failure.get('scope') not in EXPECTED:
        return result
    fields = set(failure.get('fields', []))
    if not fields or not fields <= EXPECTED[failure['scope']]:
        return result
    if affected['problem'] != repr(RuntimeError(failure['scope'])):
        return result
    # Static identity/fault validation must precede this readiness check.
    if not failure.get('static_and_fault_checks_passed'):
        return result
    early, late = peer['stop']['fence'], affected['stop']['fence']
    pc, ac = controls_for(peer, client), controls_for(affected, client)
    if len(pc) != 1 or len(ac) != 1:
        return result
    if not (peer['stop']['reason'] == 'source_withdrawal_or_terminal'
            and source['ended'] <= withdrawal['monotonic_before'] <= pc[0]['at'] <= early
            and early <= failure['at'] <= late <= early + WINDOW
            and withdrawal['monotonic_before'] <= ac[0]['at'] <= early + WINDOW
            and early - source['ended'] <= WINDOW):
        return result
    return dict(accepted=True, peer_transition=True,
                reason='Bounded readiness change after peer normal STOP',
                affected_role=affected['role'], fields=sorted(fields),
                source_end=source['ended'], first_STOP=early, later_STOP=late,
                late_NEUTRAL_observed=ac[0]['at'], original_problem=affected['problem'])

def positioning_progress(native_entry, source, samples):
    """Trip is an event; actual settled progress determines the next geometry."""
    if not samples or not source.get('success') or source.get('reason') != 'positioning_trip':
        raise ValueError('A successful source trip and independent raw samples are required')
    if not math.isfinite(native_entry):
        raise ValueError('Finite native entry required')
    crossing = [v for v in samples if v['p'] - native_entry <= -.13
                and source['started'] <= v['time'] <= source['ended']
                and 0 <= source['ended'] - v['time'] < WINDOW and v['status'] == 1]
    if not crossing:
        raise ValueError('No fresh independent enabled raw trip before source end')
    final_delta = samples[-1]['p'] - native_entry
    if not final_delta <= -2 * BIN:
        raise ValueError('No unambiguous negative settled progress')
    if any(not math.isfinite(v['p']) or abs(v['p'] - native_entry) > .32 for v in samples):
        raise ValueError('Original positioning travel boundary')
    return dict(trip_witness=crossing[-1], terminal_delta=final_delta,
                minimum_net_progress=2 * BIN, final_trip_threshold_reapplied=False)
