"""Join a saved release event to already raw-matched feedback and both proofs.

This is one layer of the actual-capture auditor, not a complete qualification.
The caller must first validate capture hashes, source identities, full PVT/raw
packet joins, native limits and stop proofs. Recorder arrival times are never
substituted for the two supervisors' independently recorded arrival times.
"""
import copy
from types import SimpleNamespace

from contact_release_trigger import POSITION_BIN
from contact_release_witness import event_clock, finite
from contact_release_margin import margin_packets


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def moving_event(parent, monitor, producer, feedback, events, face):
    require(face in ('upper','lower'),'Mapped event face required')
    event=parent['moving_release_event'];start=parent['start'];end=event['host_time']
    event_clock(event,start,end)
    require(producer['started']==start and producer['planned_duration']==26. and
        producer['release_protocol']=='contact_moving_unload_v1' and
        producer['release_trigger']==end and producer['success'] is True and
        producer['reason']=='moving_release','Producer does not attest this moving event')
    require(all(finite(producer[k]) and end<=producer[k]<=end+.004 for k in ('release_received','ended')),
            'Producer release reception/end outside4ms')
    require(producer['release_received']<=producer['ended'],'Producer release chronology reversed')
    require(finite(parent['moving_release_dispatched']) and end<=parent['moving_release_dispatched']<=end+.004,
            'Parent dispatch completion outside4ms')
    dispatch=[r for r in events if r['type']=='C_MOVING_RELEASE_DISPATCH']
    require(len(dispatch)==1 and dispatch[0]['witness']==event and
        end<=dispatch[0]['time']<=end+.004,'Saved moving dispatch is missing, repeated or late')
    require(set(event['axes'])=={'1','2','3'},'All event axes required')
    sign=1 if face=='lower' else -1
    boundary=-334.6786850441074 if face=='lower' else -328.99126610741183
    indexed={a:{r['feedback_count']:r for r in feedback[a]} for a in (1,2,3)}
    require(all(len(indexed[a])==len(feedback[a]) for a in indexed),'Duplicate recorded feedback count')
    intervals={};margins={}
    for axis in (1,2,3):
        claim=event['axes'][str(axis)];last=claim['last_feedback_count'];count=claim['samples']
        require(type(last)is int and type(count)is int and 5<=count<=64 and last>=count,
                'Invalid event packet interval')
        rows=[indexed[axis].get(n) for n in range(last-count+1,last+1)]
        require(all(r is not None for r in rows),'Event packet interval absent from capture')
        require(all('_raw' in r and r['_status']==1 and r['absolute_position_valid'] is True and
            r['target_active'] is True for r in rows),'Event selected inactive or unmatched raw packet')
        times=[r['receive_time'] for r in rows]
        require(all(finite(t) for t in times) and end-.020<=times[0]<=end-.015 and
            0<=end-times[-1]<.020 and all(0<b-a<.020 for a,b in zip(times,times[1:])),
            'Event acquisition history outside original bounds')
        delta=rows[-1]['position']-rows[0]['position'];direction=sign if axis!=3 else -sign
        require(finite(delta) and direction*delta>=POSITION_BIN-1e-8 and
            delta*1000==claim['delta_mrad'] and (end-times[-1])*1000==claim['last_age_ms'] and
            times[-1]<=claim['latest_host_time']<=end,'Recorded movement differs from event')
        # These objects contain only raw-matched acquisitions, not fabricated
        # supervisor arrival timestamps.
        pair=margin_packets([SimpleNamespace(sequence=r['feedback_count'],
            receive_time=r['receive_time'],position=r['position']) for r in rows],end,direction)
        require(pair is not None,'Recorded event lacks interior4ms movement margin')
        margins[str(axis)]=pair
        intervals[str(axis)]=dict(first_sequence=last-count+1,last_sequence=last,
            first_receive_time=times[0],last_receive_time=times[-1])
    require(max(c['latest_host_time'] for c in event['axes'].values())==end,
            'Event time is not a selected parent callback')
    last_b=indexed[2][event['axes']['2']['last_feedback_count']]
    clearance=sign*(last_b['position']-boundary)
    require(clearance>=2*POSITION_BIN and clearance*1000==event['clearance_mrad'],
            'Recorded event clearance differs')
    observers={}
    for label,proof in (('parent',parent['c26']),('monitor',monitor['C26'])):
        binding=proof['release_binding'];verified=binding['verified']
        require(proof['protocol']=='contact_moving_unload_v1' and proof['failure'] is None and
            proof['plan_started']==start and binding['failure'] is None and binding['proposal']==event and
            verified is not None and verified['event']==event,'Saved observer binding differs')
        require(all(finite(t) and end<=t<=end+.004 for t in
            (binding['proposal_arrival'],verified['verified_at'])) and
            binding['proposal_arrival']<=verified['verified_at'],'Observer binding outside4ms')
        require(verified['motion_margin']==margins,'Observer interior packet proof differs from capture')
        for axis in (1,2,3):
            selected=verified['packets'][str(axis)]
            require(all(selected[k]==v for k,v in intervals[str(axis)].items()),
                    'Observer selected another raw interval')
            arrival=selected['independent_last_arrival']
            require(finite(arrival) and selected['last_receive_time']<=arrival<=verified['verified_at'],
                    'Observer packet arrival chronology differs')
            if label=='parent':
                require(arrival==event['axes'][str(axis)]['latest_host_time'],
                        'Parent packet arrival differs from its own event')
        near=indexed[2].get(verified['prior_near_sequence'])
        require(near is not None and '_raw' in near and near['_status']==1 and
            near['target_active'] is True and near['absolute_position_valid'] is True and
            start<=near['receive_time']<=end and
            sign*(near['position']-boundary)<=2*POSITION_BIN and
            verified['prior_near_receive_time']==near['receive_time'] and
            near['receive_time']<=verified['prior_near_arrival']<=verified['verified_at'],
            'Observer prior near-face witness absent from raw capture')
        observers[label]=dict(verified_at=verified['verified_at'],
            last_arrivals={a:p['independent_last_arrival'] for a,p in verified['packets'].items()})
    return dict(event=copy.deepcopy(event),end=end,raw_intervals=intervals,
        interior_motion_pairs=margins,observers=observers,
        scope='Raw-matched event layer only. Actual neutral/source ACK, FD, complete native coverage and stop tail are separate checks.')
