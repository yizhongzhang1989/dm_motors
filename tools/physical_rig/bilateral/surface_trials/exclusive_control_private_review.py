"""Saved-only review of exclusive ownership, raw CAN output and stop evidence."""
import json
from pathlib import Path


def read(path):
    return json.loads(Path(path).read_text())


def decode(data):
    b=bytes.fromhex(data);assert len(b)==8
    codes=[b[0]*256+b[1],b[2]*16+(b[3]>>4),(b[3]&15)*256+b[4],
           b[5]*16+(b[6]>>4),(b[6]&15)*256+b[7]]
    return codes, codes[4]*20/4095-10


def review(folder):
    folder=Path(folder);p=folder/'probe';cfg=read(folder/'config.json');r=read(p/'RESULT.json')
    parent=read(folder/'RESULT.json')
    assert cfg['virtual'] is True and cfg['namespace'].startswith('/session307/')
    assert r['passed'] and parent['passed'] and not parent['actual_hardware_changed']
    assert all(v['reaped'] and v['returncode']==0 for v in parent['children'])
    controls=r['controls'];marks=r['marks']
    assert all(v['reply']['success']==v['expected']for v in controls)
    assert len({(v['axis'],v['client'],v['request_id'])for v in controls})==len(controls)
    for v in controls:
        q=v['request'];assert (q['kind'],q['operation'],q['token'],q['client_id'],q['request_id'])==(
            v['kind'],v['operation'],v['token'],v['client'],v['request_id'])
    starts=min(v['sent']for v in controls);finish=max(v['reply']['at']for v in controls)+2.
    completions=[v['value']for v in read(p/'COMPLETIONS.json')]
    selected=[v for v in completions if starts<=v['send_completed_steady']*1e-9<=finish]
    assert len(selected)>1000 and all(b['dispatch_id']==a['dispatch_id']+1 for a,b in zip(selected,selected[1:]))
    assert len({v['epoch']for v in selected})==1
    wire=read(p/'WIRES.json');raw={(v['axis'],v['data'],v['received']):v for v in wire}
    assert len(raw)==len(wire)
    for v in selected:
        f=v['frame'];key=(f['can_id'],bytes(f['data']).hex(),f['received_steady']*1e-9)
        assert key in raw and v['send_started_steady']<=v['send_completed_steady']
        assert v['residual']['fault']==0
    statuses=read(p/'BROKER-STATES.json')
    assert statuses and all(v['value']['backend']=='virtual' and v['value']['observer_dropped']==0 and
                            not v['value']['error']for v in statuses)
    states=read(p/'STATES.json');assert states and all(v['simulated']for v in states)
    targets=read(p/'TARGETS.json');replies=read(p/'REPLIES.json')
    rp={(v['axis'],v['client'],v['request_id']):v for v in replies if v['kind']==11}
    rx=read(p/'RX.json')
    off={axis:[v['received']for v in rx if v['can_id']==0 and len(v['data'])==16 and
               bytes.fromhex(v['data'])[0]&15==axis and bytes.fromhex(v['data'])[0]>>4==0]for axis in (1,3)}

    def frames(axis,start,end):
        return [v for v in selected if v['frame']['can_id']==axis and start<=v['send_completed_steady']*1e-9<end]

    def stop_after(axis,time):
        return next(v['send_completed_steady']*1e-9 for v in frames(axis,time,finish)
                    if bytes(v['frame']['data']).hex()=='fffffffffffffffd')

    report=[]
    for axis in (1,3):
        claim=next(v for v in controls if v['axis']==axis and v['kind']==14 and v['operation']==1 and v['expected'])
        delegation=next(v for v in controls if v['axis']==axis and v['kind']==14 and v['operation']==4 and v['expected'])
        takeover=next(v for v in controls if v['axis']==axis and v['kind']==14 and v['operation']==5 and v['expected'])
        assert len({claim['reply']['token'],delegation['reply']['token'],takeover['reply']['token']})==3
        assert all(len(v['reply']['token'])==64 for v in (claim,delegation,takeover))
        q=takeover['request']['task']['target'];assert q['kp']==q['torque']==q['position']==q['velocity']==0 and q['kd']==.3
        history=frames(axis,takeover['sent'],marks['unconditional_stop'])
        first=next(v for v in history if v['context']['present'] and v['context']['publisher_id']=='exclusive_takeover')
        brake_start=first['send_completed_steady']*1e-9
        braking=[v for v in history if v['send_completed_steady']*1e-9>=brake_start]
        assert len(braking)>80
        for v in braking:
            code,t=decode(bytes(v['frame']['data']).hex())
            assert code[2]==0 and code[3]==245 and abs(t)<.005
            assert v['context']['present'] and v['context']['source_id']=='guardian'
        old=[v for v in targets if v['axis']==axis and v['client']=='source'and
             marks['takeover_'+str(axis)]<v['at']<marks['unconditional_stop']]
        received=[rp[axis,v['client'],v['request_id']]for v in old if (axis,v['client'],v['request_id'])in rp]
        assert len(old)>60 and len(received)>40 and all(not v['success']for v in received)
        new=[v for v in targets if v['axis']==axis and v['client']=='guardian'and
             marks['takeover_'+str(axis)]<v['at']<marks['unconditional_stop']]
        assert sum(rp.get((axis,v['client'],v['request_id']),{}).get('success',False)for v in new)>50
        stop=stop_after(axis,marks['unconditional_stop'])
        assert 0<=stop-marks['unconditional_stop']<.020
        ack=next(t for t in off[axis]if t>=stop);assert ack-stop<.020
        assert not any(bytes(v['frame']['data']).hex()=='fffffffffffffffc'for v in frames(axis,stop,marks['after_stop']))
        expiry=r['expiries'][str(axis)];expired_stop=stop_after(axis,expiry['sent'])
        assert expiry['sent']+.12<=expired_stop<=expiry['reply']['at']+.12+.020
        expiry_ack=next(t for t in off[axis]if t>=expired_stop);assert expiry_ack-expired_stop<.020
        after=[v for v in states if v['axis']==axis and marks['owner_expired']<=v['at']<=finish]
        assert after and all(v['status']==0 and v['phase']==0 for v in after)
        assert max(v['at']for v in after)-min(v['at']for v in after)>=2.
        if cfg.get('exclusive_startup'):
            assert claim['reply']['token']!=cfg['previous_tokens'][str(axis)]['root']
            assert not any(bytes(v['frame']['data']).hex()=='fffffffffffffffc'for v in frames(axis,starts,claim['sent']))
            initial=[v for v in targets if v['axis']==axis and v['at']<marks['protected_startup_end']]
            assert len(initial)>30 and all(not rp.get((axis,v['client'],v['request_id']),{}).get('success',False)for v in initial)
        else:
            legacy=[v for v in frames(axis,starts,marks['legacy_end'])if v['context']['present'] and v['context']['source_id']=='legacy']
            assert len(legacy)>20
        report.append(dict(axis=axis,brake_frames=len(braking),old_targets_published=len(old),old_targets_with_rejection=len(received),
                           old_targets_without_reply=len(old)-len(received),takeover_to_first_brake_ms=(brake_start-takeover['sent'])*1000,
                           stop_to_FD_ms=(stop-marks['unconditional_stop'])*1000,FD_to_disabled_feedback_ms=(ack-stop)*1000,
                           owner_expiry_upper_to_FD_ms=(expired_stop-expiry['reply']['at']-.12)*1000))
    # A rejected takeover preserves the old writer for the complete following40ms.
    failed=next(v for v in controls if v['kind']==14 and v['operation']==5 and not v['expected'])
    assert failed['request']['task']['target']['torque']==.02
    before=[v for v in frames(1,marks['invalid_takeover'],marks['invalid_takeover']+.035)if v['context']['present']]
    assert len(before)>8 and all(v['context']['source_id']=='source'for v in before)
    # Finite task overrides the delegated stream until its own FD.
    task=next(v for v in controls if v['kind']==7 and v['expected']);task_stop=stop_after(1,task['sent'])
    task_frames=[v for v in frames(1,task['reply']['at']+.005,task_stop)if bytes(v['frame']['data']).hex()not in ('fffffffffffffffc','fffffffffffffffd')]
    assert len(task_frames)>40
    for v in task_frames:
        bits,torque=decode(bytes(v['frame']['data']).hex());assert bits[2]==bits[3]==0 and abs(torque)<.025
    rejected=[v for v in controls if not v['expected']]
    assert {v['kind']for v in rejected}>={1,2,3,6,7,8,9,10,12,13,14}
    writer_expiry=[]
    if cfg.get('brake_expiry'):
        pause=marks['brake_source_pause'];stopped=marks['brake_source_stopped']
        for axis in (1,3):
            fd=stop_after(axis,pause)
            before=[v for v in frames(axis,pause-.020,fd)if v['context']['present']]
            assert before and all(v['context']['source_id']=='guardian'for v in before)
            for v in before:
                bits,torque=decode(bytes(v['frame']['data']).hex())
                assert bits[2]==0 and bits[3]==245 and abs(torque)<.005
            deadline=max(v['context']['valid_until_steady']*1e-9 for v in before)
            assert 0<=fd-deadline<.020 and 0<=fd-pause<.040
            assert any(pause<v['at']<stopped and v['axis']==axis and v['client']=='source'for v in targets)
            assert not any(v['at']>pause and v['at']<stopped and v['axis']==axis and v['client']=='guardian'for v in targets)
            ack=next(t for t in off[axis]if t>=fd);assert ack-fd<.020
            writer_expiry.append(dict(axis=axis,pause_to_FD_ms=(fd-pause)*1000,
                                      recorded_target_deadline_to_FD_ms=(fd-deadline)*1000,
                                      old_source_still_publishing=True))
    result=dict(passed=True,private_only=True,exclusive_startup=bool(cfg.get('exclusive_startup')),
                protocol_requests=len(controls),rejected_control_requests=len(rejected),
                contiguous_completions=len(selected),observer_dropped=0,axes=report,
                target_messages_without_reply=sum((v['axis'],v['client'],v['request_id'])not in rp for v in targets),
                finite_task_frames=len(task_frames),actual_hardware_changed=False,hardware_admission=False,
                limitation='Private independent axes and synchronous host send completion; not physical CAN acknowledgement, calibrated stopping, pulse cutoff or deployment timing qualification. Unreceipted published targets are not counted as rejected.')
    if cfg.get('brake_expiry'):result['writer_expiry']=writer_expiry
    return result
