"""Independent saved-only audit of the recording receipt before bilateral START."""
import math


def require(value,message):
    if not value:raise ValueError(message)


def finite(value):return type(value)in(int,float)and math.isfinite(value)


def audit_recording_barrier(events,recorder,feedback,states,actions):
    receipts=[r for r in events if r.get('type')=='ARM_RECORDING_QUALIFIED']
    starts=[r for r in events if r.get('type')=='START_DISPATCH']
    require(len(receipts)==len(starts)==1,'One recording receipt and one START dispatch required')
    receipt,start=receipts[0],starts[0];ack=receipt.get('acknowledgement')
    require(type(ack)is dict and ack==recorder.get('arm_recording_qualification') and
            recorder.get('arm_recording_rejection')is None,'Parent/recorder qualification differs or rejected')
    require(ack.get('type')=='ARM_RECORDING_QUALIFIED' and ack.get('whole_recording_continuous')is True,
            'Recording qualification identity/continuity')
    sent,at,event,dispatch=(ack.get('request_sent'),ack.get('qualified_at'),receipt.get('time'),start.get('sent_time'))
    require(all(finite(v)for v in(sent,at,event,dispatch,start.get('time')))and
            sent<=at<=event<=dispatch<=start['time'] and dispatch-sent<.2 and dispatch-at<.02,
            'Recording receipt stale or reordered before START')
    require(set(ack.get('axes',{}))=={'1','2','3'},'Recording qualification axes')
    checked={}
    for axis in (1,2,3):
        claimed=ack['axes'][str(axis)]
        lane=[r for r in feedback if r['axis']==axis and r['host_time']<=at]
        require(bool(lane),'Missing pre-START feedback')
        counts=[r['feedback_count']for r in lane];clocks=[r['receive_time']for r in lane]
        require(all(type(v)is int and v>0 for v in counts)and counts==list(range(counts[0],counts[-1]+1)),
                'Whole pre-START feedback count loss/replay')
        require(all(finite(t)for t in clocks)and all(b>=a for a,b in zip(clocks,clocks[1:])),
                'Pre-START acquisition clock regression')
        expected=dict(first_count=counts[0],last_count=counts[-1],count=len(lane),
                      first_acquired=clocks[0],last_acquired=clocks[-1])
        require(claimed==expected and len(lane)>=100 and clocks[-1]-clocks[0]>=.2,
                'Claimed pre-START history differs from saved messages')
        require(sent<=clocks[-1]<=at and dispatch-clocks[-1]<.02 and
                all(r['target_active']is False and r['absolute_position_valid']is True for r in lane),
                'Pre-START feedback active, invalid or stale')
        lane_state=[r for r in states if r['axis']==axis and r['host_time']<=at]
        require(bool(lane_state),'Missing pre-START state')
        last=lane_state[-1]
        require(sent<=last['host_time']<=at and last['phase']==last['status']==0 and last['target_active']is False,
                'Pre-START state lacks current disabled witness')
        enabled=[r['_time']for r in actions[axis]if r['_kind']=='FC']
        require(enabled and all(finite(t)and t>=dispatch for t in enabled),'Enable preceded recorded START barrier')
        checked[str(axis)]=dict(expected,state_time=last['host_time'],first_raw_enable=min(enabled))
    return dict(qualified=True,request_sent=sent,qualified_at=at,receipt_event=event,start_dispatch=dispatch,
                axes=checked,scope='Saved typed history and raw enable chronology; complete original raw/typed joins and off tails remain separately required.')
