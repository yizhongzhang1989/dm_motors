"""Offline replay of the actual parent's matched-motion and polling history."""
from dataclasses import asdict
from ac_moving_coast_policy import Sample, FIRST_ELAPSED, LAST_ELAPSED, HISTORY_NS
from ac_moving_coast_schedule import Schedule
from ac_moving_coast_stop import SPEC


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def audit(parent, parent_wire):
    stop = parent['planned_stop']; log = parent['motion_observer']
    require(stop is not None and stop['spec'] == SPEC and log is not None,
            'Missing selected matched-motion stop/log')
    go = round(stop['C_start']*1e9)
    require(log['go_ns'] == go and log['match_failure'] is None
            and log['schedule_failure'] is None, 'Failed or rebound motion observer')
    decision = stop['motion']['decision']; at = decision['at']
    require(go+FIRST_ELAPSED <= at <= go+LAST_ELAPSED and
            stop['deadline'] == at*1e-9 and
            stop['latest_issue'] == stop['motion']['latest_issue']*1e-9 and
            stop['motion']['latest_issue'] == at+4_000_000 and
            stop['deadline'] <= stop['triggered_at'] <= stop['latest_issue'],
            'Motion stop clock binding differs')
    raw = {}
    for r in parent_wire:
        b = bytes.fromhex(r['data_hex'])
        if (r['kind'] == 'RX' and r['can_id'] == 0 and len(b) == 8
                and b[0] & 15 in (1,3) and
                not (b[1] == 0 and b[2] in (0x33,0x55,0xaa))):
            require(r['length'] == 8 and
                    not any(r[k] for k in ('fd','error','extended','rtr')),
                    'Malformed compact motion source')
            key = (b[0] & 15, r['received_steady'])
            require(key not in raw, 'Duplicate raw motion acquisition')
            raw[key] = (b[1]*256+b[2], b[0] >> 4, r['host_ns'])
    observations = log['observations']; previous = -1; counts = {1:0,3:0}
    require(observations and len(observations) <= 5000, 'Missing/oversized motion history')
    for r in observations:
        require(set(r) == {'axis','acquired','delivered','position','status'} and
                all(type(v) is int for v in r.values()) and r['axis'] in counts,
                'Invalid motion observation row')
        key = (r['axis'],r['acquired']); source = raw.get(key)
        require(source is not None and (r['position'],r['status']) == source[:2]
                and r['status'] == 1, 'Motion observation differs from raw code/status')
        require(r['delivered'] >= source[2] and previous <= r['delivered'] and
                0 <= r['delivered']-r['acquired'] < 20_000_000,
                'Motion availability precedes raw arrival or is stale/reordered')
        previous = r['delivered']; counts[r['axis']] += 1
    require({str(k):v for k,v in counts.items()} == log['matched_counts'] == stop['matched_counts'],
            'Matched motion counts differ')
    for axis in counts:
        actual = [r['acquired'] for r in observations if r['axis'] == axis]
        require(actual, 'Missing axis motion history')
        expected = sorted(t for a,t in raw if a == axis and
                          go+FIRST_ELAPSED-HISTORY_NS <= t <= actual[-1])
        require(actual == expected, 'Interior raw motion acquisition omitted/reordered')
    schedule = Schedule(go); index = 0
    polls = log['polls']; require(polls and len(polls) <= 1024, 'Invalid decision poll history')
    outcome = None
    for j,row in enumerate(polls):
        now = row['observed_ns']
        while index < len(observations) and observations[index]['delivered'] <= now:
            r = observations[index]
            schedule.offer(r['axis'], Sample(r['acquired'],r['delivered'],r['position'],r['status']),r['delivered'])
            index += 1
        require(schedule.evaluations == row['evaluations_before'], 'Missing earlier decision ticks')
        outcome = schedule.poll(now, True)
        require(schedule.evaluations == row['evaluations_after'] and
                (None if outcome is None else asdict(outcome)) == _tuples(row['decision']),
                'Actual polling replay differs')
        require(outcome is None or j == len(polls)-1, 'Polls continued after stop decision')
    require(outcome is not None and index == len(observations) and
            asdict(outcome) == _tuples(stop['motion']), 'Final moving evidence differs')
    schedule.check_issue(round(stop['triggered_at']*1e9))
    request_times = {}
    for axis in (1,3):
        requests = [r for r in parent['requests'] if r['axis'] == axis and r.get('operation') == 2]
        require(requests and stop['triggered_at'] <= requests[0]['sent'] <= stop['latest_issue'],
                'Actual FD request missed original4ms issuance window')
        request_times[str(axis)] = requests[0]['sent']
    return dict(passed=True, decision=decision, matched_counts=counts,
                replayed_decision_ticks=schedule.evaluations, polls=len(polls),
                service_lag_ns=stop['motion']['observed_at']-at,
                actual_request_times=request_times, hardware_qualification=False,
                scope='Actual parent raw availability, complete matched prefixes and logical decision ticks. Current native/source guards, exact command prefix and both complete off tails require separate audits.')


def _tuples(value):
    """Normalize JSON arrays only where immutable predicate evidence uses tuples."""
    if value is None:
        return None
    value = dict(value); decision = dict(value['decision'])
    evidence = dict(decision['evidence'])
    for key in ('directed_bins','counts'):
        evidence[key] = tuple(tuple(row) for row in evidence[key])
    decision['evidence'] = evidence; value['decision'] = decision
    return value
