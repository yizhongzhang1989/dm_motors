"""Independent saved-capture check for the optional old-target rejection.

Call only after the original raw/source/zero/FD/stop audit has passed. This
checks recorded publications and each observer's claims without executing the
online classifier. An incomplete capture cannot acquire release qualification.
"""
import math


def require(value, reason):
    if not value:
        raise ValueError(reason)


def stamp(row):
    s = row['header']['stamp']
    require(type(s['sec']) is int and type(s['nanosec']) is int and
            0 <= s['nanosec'] < 10**9, 'Saved source stamp schema')
    return s['sec'] * 10**9 + s['nanosec']


def audit_withdrawn_target(parent, monitor, targets, controls, replies, commands, first_raw_zero):
    require(parent['execution_complete'] is True and monitor['success'] is True,
            'Withdrawn-target audit requires complete original protocol')
    summary = parent['producer_summary']
    start = summary['started']
    require(type(start) in (int,float) and math.isfinite(start) and start >= 0,
            'Invalid fixed26 producer START')
    event = start + 26.
    require(summary['release_protocol'] == 'unloaded_fixed26_v1' and
            summary['planned_duration'] == 26. and summary['release_trigger'] == event and
            summary['success'] is True and event <= summary['ended'] <= event + .004,
            'Producer does not bind complete fixed26 endpoint')
    for proof in (parent['c26'], monitor['C26']):
        require(proof['protocol'] == 'unloaded_fixed26_v1' and proof['plan_started'] == start,
                'Independent fixed26 START differs')
        bound = proof['release_binding']
        require(bound['failure'] is None and bound['event_time'] == event and
                bound['protocol'] == 'unloaded_fixed26_v1' and
                bound['verified'] == dict(protocol='unloaded_fixed26_v1', started=start,
                                         endpoint=event, motion_witness=False),
                'Independent fixed26 endpoint differs')
    source = parent['c26']['sources']['3']
    rejected = [r for r in replies if r['axis'] == 3 and r['client_id'] == source and
                r['kind'] == 11 and r['target_sequence'] > 2 and r['success'] is False and
                r['message'] == 'stale or replayed target from this publisher']
    require(len(rejected) <= 1, 'Multiple stale C target rejections')
    proofs = (parent['c26'], monitor['C26'])
    require(all(p['failure'] is None for p in proofs), 'Failed original C proof')
    claims = [p['withdrawn_target_reply'] for p in proofs]
    if not rejected:
        require(all(c['candidate'] is None and c['confirmed'] is None and c['pending'] is False
                    for c in claims), 'Unrecorded withdrawn target claim')
        return dict(rejections=0, qualified=True)
    rejection = rejected[0]
    seq = rejection['target_sequence']
    require(type(seq) is int and seq > 2 and rejection['request_id'] == seq,
            'Saved stale target identity')

    def one(rows, predicate, name):
        chosen = [r for r in rows if predicate(r)]
        require(len(chosen) == 1, 'Unique ' + name + ' required')
        return chosen[0]

    point = one(targets, lambda r: r['axis'] == 3 and r['client_id'] == source and
                r['sequence'] == seq and r['request_id'] == seq, 'old C target')
    request = one(controls, lambda r: r['axis'] == 3 and r['client_id'] == source and
                  r['kind'] == 2 and r['operation'] == 10 and r['request_id'] == 1 << 62,
                  'selected source NEUTRAL')
    reply = one(replies, lambda r: r['axis'] == 3 and r['client_id'] == source and
                r['kind'] == 2 and r['request_id'] == 1 << 62, 'NEUTRAL acknowledgement')
    published = one(commands, lambda r: r['axis'] == 3 and r['source'] == source and
                    r['message_type'] == 'MotorSetpoint' and r['sequence'] == seq,
                    'producer old target publication')
    neutral = one(commands, lambda r: r['axis'] == 3 and r['source'] == source and
                  r['message_type'] == 'MotorRequest' and r['request_id'] == 1 << 62,
                  'producer NEUTRAL publication')
    ts, ns, ack, rs = map(stamp, (point, request, reply, rejection))
    require(reply['success'] is True and ts < ns <= ack <= rs and 0 < ns - ts <= 50_000_000,
            'Saved target did not precede the accepted NEUTRAL fence')
    require(ts == published['stamp_sec'] * 10**9 + published['stamp_nanosec'] and
            ns == neutral['stamp_sec'] * 10**9 + neutral['stamp_nanosec'] and
            published['monotonic_after'] < neutral['monotonic_before'] <= first_raw_zero and
            event <= neutral['monotonic_before'] <= event + .004,
            'Saved producer publication/fence chronology')
    for proof, claim in zip(proofs, claims):
        candidate, confirmed = claim['candidate'], claim['confirmed']
        require(claim['pending'] is False and candidate is not None and confirmed is not None,
                'Unresolved old target rejection')
        require(all(confirmed[k] == v for k, v in candidate.items()) and
                candidate['sequence'] == seq and candidate['reply_stamp'] == rs and
                candidate['event'] == event and confirmed['target']['stamp'] == ts and
                confirmed['neutral_request_stamp'] == ns and confirmed['neutral_reply_stamp'] == ack,
                'Saved observer rejection identity/stamps differ')
        require(all(math.isfinite(t) and event <= t <= event + .004 for t in
                    (candidate['observed_at'], confirmed['confirmed_at'])) and
                candidate['observed_at'] <= confirmed['confirmed_at'] and
                confirmed['target']['observed_at'] <= confirmed['confirmed_at'],
                'Saved observer rejection resolution exceeded 4ms')
        withdrawal = proof['withdrawal_confirmed']
        require(withdrawal is not None and withdrawal['event_time'] == event and
                event <= first_raw_zero <= withdrawal['confirmed_at'] <= confirmed['confirmed_at'] and
                confirmed['first_zero'] == withdrawal['first_zero'] and
                confirmed['first_zero']['time'] == first_raw_zero,
                'Saved old target rejection lacks original raw-zero proof')
    return dict(rejections=1, sequence=seq, qualified=True, target_stamp=ts,
                neutral_stamp=ns, neutral_reply_stamp=ack, rejection_stamp=rs,
                scope='One pre-NEUTRAL target rejected; all original complete-protocol checks still required')
