"""Finite disabled C output81 read contract; never authorizes control or substitutes motion proof."""
import math
import struct
from native_mode4_move_proof import require

DURATION = 2.0
REQUEST_TTL = .05
MAX_START_DELAY = .10

def validate_request(request, source):
    require(request['client_id'] == source and request['kind'] == 12 and request['operation'] == 1,
            'Disabled output reader identity/operation changed')
    require(request['duration'] == DURATION and request['valid_for'] == REQUEST_TTL
            and request['addresses'] == [81], 'Disabled output read sensor/lifetime changed')
    require(not request['write'] and not request['raw_values'] and not request['token'] and not request['owner']
            and all(request[k] == 0 for k in ('mode','data','value','task_id','operation_id')),
            'Disabled output request has control/write fields')

def allowed(proof, state, now):
    return (proof.fc is not None and proof.fd is not None and proof.coff is not None
            and 0 <= now-proof.coff*1e-9 <= MAX_START_DELAY
            and proof.maintenance is None and proof.fresh(now) and proof.latest[3]['status'] == 0
            and state['mode'] == 4 and state['phase'] == state['status'] == 0
            and state['ready'] and state['feedback_fresh'] and state['absolute_position_valid']
            and state['activity_available'] and not any(state[k] for k in
                ('host_fault','device_fault','output_inhibited','target_active','task_active','active_source')))

def audit(rows, proof, source, epoch):
    requests = [r for r in rows if r['kind'] == 'observed_control'
                and r['value']['kind'] == 12 and r['value']['client_id'] == source]
    require(len(requests) == 1, 'Disabled output needs exactly one independently observed request')
    r = requests[0];request=r['value'];validate_request(request,source)
    require(proof['fd_ns'] is not None and proof['coff_ns'] is not None,
            'Disabled output has no original raw STOP/off')
    require(0 <= r['at']-proof['coff_ns']*1e-9 <= MAX_START_DELAY+REQUEST_TTL,
            'Disabled output request arrived outside bounded post-STOP interval')
    replies = [x['value'] for x in rows if x['kind'] == 'disabled_output_reply'
               and x['value']['client_id'] == source and x['value']['request_id'] == request['request_id']]
    require(replies and all(v == replies[0] and v['kind'] == 12 and v['success'] for v in replies),
            'Disabled output request lacks successful matching reply')
    tx={};rx={};raw=[]
    for row in rows:
        if row['kind'] not in ('TX','RX'):continue
        v=row['value'];key=(v['id'],v['ns'],tuple(v['data']))
        table=tx if row['kind']=='TX' else rx
        table[key]=table.get(key,0)+1
        b=v['data']
        if row['kind']=='RX' and v['id']==0 and b[0]&15==3 and not(b[0]==3 and b[1]==0 and b[2]in(51,85)):
            raw.append(dict(ns=v['ns'],status=b[0]>>4))
    outputs=[r['value'] for r in rows if r['kind']=='disabled_output81' and r['value']['valid']]
    require(len(outputs)>=200,'Disabled output has fewer than200 valid samples')
    require(len({v['observation_epoch']for v in outputs})==1,'Disabled output interval renewed')
    require(len({v['observation_id']for v in outputs})==len(outputs),'Duplicate disabled output metadata')
    for v in outputs:
        require(v['motor_id']==3 and v['register_address']==81 and v['sensor']=='output_encoder'
                and v['source_id']==source and v['bus_epoch']==epoch and v['task_id']==0
                and not v['device_sample_time_known'], 'Disabled output sensor/source lineage changed')
        require(proof['coff_ns']<=v['requested_steady']<=v['tx_steady']<v['rx_steady']<=v['completed_steady'],
                'Disabled output acquisition order changed')
        require(v['tx_steady']*1e-9<=r['at']+REQUEST_TTL+DURATION,'Disabled output outlived finite interval')
        require(tx.get((2047,v['tx_steady'],(3,0,51,81,0,0,0,0)))==1,'Disabled output raw TX missing/duplicate')
        expected=(3,0,51,81)+tuple(struct.pack('<I',v['raw_value']))
        require(rx.get((0,v['rx_steady'],expected))==1,'Disabled output raw RX missing/duplicate')
        require(math.isfinite(v['output_position']) and
                struct.unpack('<f',struct.pack('<I',v['raw_value']))[0]==v['output_position'],
                'Disabled output float differs from raw reply')
    outputs.sort(key=lambda v:v['rx_steady'])
    span=(outputs[-1]['rx_steady']-outputs[0]['rx_steady'])*1e-9
    gap=max(b['rx_steady']-a['rx_steady']for a,b in zip(outputs,outputs[1:]))*1e-6
    require(span>=1.9 and gap<=20.,'Disabled output coverage incomplete')
    relevant=[v for v in raw if proof['coff_ns']<=v['ns']<=outputs[-1]['rx_steady']]
    require(relevant and all(v['status']==0 for v in relevant),'C was not disabled through output capture')
    return dict(passed=True,samples=len(outputs),span_s=span,max_gap_ms=gap,
                first_reply_after_C_off_ms=(outputs[0]['rx_steady']-proof['coff_ns'])*1e-6,
                first_reply_after_C_FD_ms=(outputs[0]['rx_steady']-proof['fd_ns'])*1e-6,
                observations=outputs,physical_qualification=False)
