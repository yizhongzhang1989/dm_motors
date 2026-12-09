"""Seven100Hz constant setpoints;80ms hold,100ms hard STOP, no task."""
from copy import deepcopy
import math,struct
from native_activation_hold_probe import ActivationHoldProbe
from native_mode4_move_proof import require
from native_mode4_output_audit import audit_output
class StreamHoldProbe(ActivationHoldProbe):
    COUNT=7
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.stream_hold=None
    def begin_stream_hold(self,d,now,source):
        require(self.stream_hold is None and self.fc is not None and self.fd is None and self.failure is None,
                'Hold stream plan outside unique active interval')
        held=struct.unpack('<fHH',bytes.fromhex(self.first_target))[0]
        require(d['source']==source and isinstance(d['token'],str)and d['token'] and d['position']==held,
                'Hold stream reference/source/lease differs')
        require(math.isfinite(d['start']) and now<=d['start']<=now+.01 and
                self.fc*1e-9<=d['start']<=self.fc*1e-9+.02,'Hold stream start outside first20ms')
        self.stream_hold=dict(definition=deepcopy(d),samples=[],last_sequence=0,last_source=None)
    def position_for(self,seq):return self.stream_hold['definition']['position']
    def accept_setpoint(self,msg,now,ros_now_ns):
        h=self.stream_hold;require(h is not None and self.fd is None,'Hold source outside active plan')
        d=h['definition'];seq=msg['sequence']
        require(msg['client_id']==d['source']and msg['token']==d['token'],'Foreign hold source/lease')
        require(msg['request_id']==0 and not msg['hold_until_lease_expiry'] and msg['valid_for']==.03,
                'Hold source must be30ms nonheld')
        require(seq==h['last_sequence']+1 and 1<=seq<=self.COUNT,'Hold source sequence differs')
        stamp=msg['header']['stamp'];age=(ros_now_ns-(stamp['sec']*10**9+stamp['nanosec']))*1e-9
        published=now-age;due=d['start']+(seq-1)*.01
        require(0<=age<=.02 and -.001<=published-due<=.005,'Hold source timestamp/schedule differs')
        t=msg['target']
        require(t['mode']==4 and t['position']==self.position_for(seq) and t['velocity_limit']==.02 and t['current_ratio']==.06
                and all(t[k]==0 for k in ('velocity','torque','kp','kd')),'Hold setpoint changed position/current/velocity')
        h['last_sequence']=seq;h['last_source']=published;h['samples'].append(dict(sequence=seq,published=published,message=deepcopy(msg)))
    def activation_deadlines(self,now):
        super().activation_deadlines(now)
        h=self.stream_hold
        if h is not None and self.fd is None:
            if h['last_source'] is None:require(now-h['definition']['start']<=.02,'Hold stream absent20ms')
            else:require(now-h['last_source']<=.02,'Hold stream missing20ms')
    def completed_probe(self):
        result=super().completed_probe();h=self.stream_hold
        require(h is not None and h['last_sequence']==self.COUNT and len(h['samples'])==self.COUNT
                and 0<=self.fd*1e-9-h['last_source']<=.03,'Hold stream completion incomplete')
        return dict(result,stream_count=self.COUNT)
    def summary(self):return dict(super().summary(),stream_hold_probe=True,stream_hold=deepcopy(self.stream_hold))

def audit_stream_hold(rows,source,epoch,proof):
    require(proof.get('stream_hold_probe')and proof['failure']is None,'Stream hold audit requires fault-free profile')
    a=audit_output(rows,source,epoch,proof);samples=a['samples']
    require(len(samples)>=6,'Fewer than six active output81 samples')
    span=(samples[-1]['rx_ns']-samples[0]['rx_ns'])*1e-9
    gap=max(b['rx_ns']-a['rx_ns']for a,b in zip(samples,samples[1:]))*1e-9
    require(span>=.04 and gap<=.02,'Active output81 coverage/gap differs')
    return dict(passed=True,active_output=a,span_s=span,max_gap_s=gap,physical_qualification=False)
