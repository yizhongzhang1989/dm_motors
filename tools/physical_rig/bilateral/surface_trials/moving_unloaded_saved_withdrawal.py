"""Event-bound saved C withdrawal audit after codec/source/event joins.

Uses each observer's own stored arrival times. Recorder arrivals are used only
to locate captured messages, never as substitutes for the observer deadlines.
"""
from saved_unloaded_moving_release import endpoint, require, finite, PROTOCOL

ZERO=(32767,2047,0,0,2047)


def stamp(row):
    if 'header' in row:
        value=row['header']['stamp'];result=value['sec']*1_000_000_000+value['nanosec']
        require('source_stamp_ns' not in row or row['source_stamp_ns']==result,'Source stamp fields disagree')
        return result
    return row['source_stamp_ns']


def moving_unloaded_zero_and_fd(parent,monitor,actions,states,controls,replies,events,start,audit,source_evidence):
    """Audit the new bounded unloaded protocol after independent endpoint identity."""
    bound=endpoint(parent,monitor,parent['producer_summary'])
    require(start==bound['start'],'Withdrawal START differs')
    end=bound['end'];source=parent['c_source']
    fds=[r for r in actions[3] if r['_kind']=='FD']
    fcs=[r for r in actions[3] if r['_kind']=='FC']
    require(len(fds)==len(fcs)==1,'Normal C requires exactly one raw FC and FD')
    zeros=[r for r in actions[3] if r['_kind']=='MIT' and r['_time']>=start and r['_codes']==ZERO]
    require(bool(zeros),'No first post-GO C zero')
    zero=zeros[0]['_time'];fd=fds[0]['_time']
    require(fcs[0]['_time']<=start<=end<=zero<=end+.004,'First post-GO C zero outside event4ms')
    require(fd<=end+.190 and fd-zero>=.100,'C raw zero100ms or FD190ms failed')
    require(all(r['_codes']==ZERO for r in actions[3] if r['_kind']=='MIT' and zero<=r['_time']<fd)
            and not any(r['_kind']=='MIT' and r['_time']>=fd for r in actions[3]),
            'Nonzero C after source zero or MIT after FD')
    require(end<=source_evidence['source_request']<=zero,'Raw zero precedes selected source publication')
    observers={}
    for label,proof in (('parent',parent['c26']),('monitor',monitor['C26'])):
        require(proof['failure'] is None and proof['protocol']==PROTOCOL and
            abs(proof['first_raw_zero']-zero)<=2e-9 and abs(proof['fd_wire']-fd)<=2e-9,
            'C observer raw evidence differs')
        fence=proof['fd_fence'];confirmation=proof['withdrawal_confirmed']
        require(finite(fence) and zero+.100<=fence<=fd<=end+.190,'C FD fence lacks actual100ms zero hold')
        require(confirmation is not None and confirmation['event_time']==end and
            confirmation['independent_endpoint']==proof['release_binding']['verified'],
            'C withdrawal lacks the same independently verified endpoint')
        z=confirmation['first_zero'];confirmed=confirmation['confirmed_at']
        require(z['time']==zero and z['data_hex']=='7fff7ff0000007ff' and
            zero<=z['observed_at']<=confirmed<=end+.004 and
            (proof['release_binding']['verified']['verified_at'] if bound['motion_witness'] else end)<=confirmed and end<=confirmed,
            'Actual C zero observation/confirmation outside4ms')
        for name,operation in (('neutral',10),('fd',2)):
            request,reply=proof[name+'_request'],proof[name+'_reply']
            require(request['client_id']==reply['client_id']==source and
                request['kind']==reply['kind']==2 and request['operation']==operation and
                request['request_id']==reply['request_id'] and reply['success'] is True,
                'Selected C request/reply identity differs')
            request_rows=[r for r in controls if r['axis']==3 and r['client_id']==source and r['kind']==2 and
                r['request_id']==request['request_id'] and r['operation']==operation and stamp(r)==stamp(request)]
            reply_rows=[r for r in replies if r['axis']==3 and r['client_id']==source and r['kind']==2 and
                r['request_id']==reply['request_id'] and r['success'] is True and stamp(r)==stamp(reply)]
            require(len(request_rows)==len(reply_rows)==1,'C observer operation absent or duplicated in capture')
            require(request_rows[0]['valid_for']==request['valid_for'] and
                stamp(request)<=stamp(reply),'C request validity or reply source chronology differs')
            require(finite(request['observed_at']) and finite(reply['observed_at']), 'Invalid C observer operation time')
            if name=='neutral':
                require(request['request_id']==source_evidence['source_request_id']==1<<62 and
                    request['valid_for']==.05 and end<=request['observed_at']<=confirmed and
                    end<=reply['observed_at']<=confirmed,'Selected C neutral/ACK outside4ms')
                age=request['source_now_ns']-request['source_stamp_ns']
                published=request['observed_at']-age*1e-9
                require(type(request['source_now_ns']) is int and type(request['source_stamp_ns']) is int and
                    0<=age<20_000_000 and end<=published<=zero and
                    confirmation['source_publication']==published and
                    confirmation['request_seen']==request['observed_at'] and
                    confirmation['reply_seen']==reply['observed_at'],
                    'C source publication or own observer receipt differs')
            else:
                require(fence<=request['observed_at']<=fence+.050 and
                    fence<=reply['observed_at']<=fence+.050,'C FD observer reply outside fence50ms')
        observers[label]=dict(confirmed_at=confirmed,zero_observed_at=z['observed_at'],
            source_publication=confirmation['source_publication'],fd_fence=fence,
            fd_reply_observed_at=proof['fd_reply']['observed_at'])
    submission=parent['C_FD_submission']
    require(submission['fence']==parent['c26']['fd_fence']==monitor['C26']['fd_fence'] and
        submission['fence']<=submission['submitted']<=submission['returned']<=end+.190 and
        submission['submitted']<=fd,'C FD submission is not actual wire proof')
    retired=[r for r in states if r['axis']==3 and r['phase']==2 and r['status']==1 and
        r['output_inhibited'] and r['error']=='Source requested neutral output' and not r['active_source'] and
        not r['target_active'] and end<=r['host_time']<=fd]
    require(bool(retired),'C source retirement absent from recorded state')
    for kind in ('C_GO_DISPATCH','C_FD_DISPATCH'):
        require(sum(r['type']==kind for r in events)==1,'C dispatch missing or repeated')
    return dict(first_raw_zero=zero,actual_fd_tx=fd,raw_zero_hold_s=fd-zero,
        zero_code_tuple=list(ZERO),source_zero_is_not_physical_zero_torque=True,
        event_time=end,observers=observers)
