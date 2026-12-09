"""Independent checks of bounded STOP recovery and actually observed FD."""


def review_recovery(records, result, capture, role):
    plan = records.get('stop_recovery')
    retries = [v for v in records['marks'] if v['label']=='STOP-RETRY']
    if plan is None:
        assert not retries
        stops=[q for q in records['requests'] if q['operation']==2]
        assert len(stops) in (0,3)
        assert result['problem'] is None or not stops
        return None
    assert plan['period_ns']==50_000_000 and plan['maximum_retries']==19
    assert plan['deadline']==plan['started']+1_000_000_000
    assert plan['done_at'] is not None
    assert plan['started']<=plan['done_at']==plan['last_poll']<plan['deadline']
    assert plan['retries']==len(retries)<=19
    requests = [q for q in records['requests'] if q['operation']==2]
    assert len(requests)==3*(1+len(retries))
    assert [q['axis'] for q in requests[:3]]==[1,2,3]
    assert requests[2]['at']<=plan['started']
    assert all(q['at']<requests[0]['at'] for q in records['requests'] if q['operation']!=2)
    previous = plan['started']
    for number, retry in enumerate(retries,1):
        assert retry['round']==number
        assert previous+50_000_000<=retry['at']<plan['done_at']
        batch=requests[3*number:3*(number+1)]
        assert retry['requests']==batch
        assert [q['axis'] for q in batch]==[1,2,3]
        assert retry['at']<=batch[0]['at']<=batch[1]['at']<=batch[2]['at']<plan['deadline']
        previous=retry['at']
    observed = {}
    for axis, stamp in result['fd'].items():
        frames=[r['value']['frame'] for r in capture['completed']
                if r['value']['frame']['received_steady']==stamp]
        assert len(frames)==1
        assert frames[0]['can_id']==int(axis) and frames[0]['data']==[255]*7+[253]
        if stamp>=requests[0]['at']:
            preceding=[q for q in requests if q['axis']==int(axis) and 0<=stamp-q['at']<=20_000_000]
            assert preceding
            observed[axis]=dict(request_id=preceding[-1]['id'],
                                request_to_FD_ms=(stamp-preceding[-1]['at'])/1e6)
    assert set(result['fd'])=={'1','3'} and result['tail_witness']
    for q in requests:
        matches=[r for r in records['replies'] if r['axis']==q['axis']
                 and r['value']['client_id']=='session287-ac-onset-'+role
                 and r['value']['request_id']==q['id']]
        assert len(matches)==1 and matches[0]['value']['success']
        assert q['at']<=matches[0]['at']<=plan['done_at']
        independent=[r for r in capture['control_replies'] if r['axis']==q['axis']
                     and r['value']['client_id']=='session287-ac-onset-'+role
                     and r['value']['request_id']==q['id']]
        assert len(independent)==1 and independent[0]['value']==matches[0]['value']
        assert 0<=independent[0]['at']-q['at']<50_000_000
    return dict(passed=True,retries=len(retries),
                confirmation_ms=(plan['done_at']-plan['started'])/1e6,
                recovery_FD=observed,first_stop_at=requests[0]['at'])
