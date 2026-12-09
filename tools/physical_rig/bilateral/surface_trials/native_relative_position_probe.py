"""One bounded relative-position sign probe, not a force-release qualification."""
from copy import deepcopy
import struct
from native_stream_hold_probe import StreamHoldProbe
from native_mode4_move_proof import MoveProof,require,POSITION_BIN
class RelativePositionProbe(StreamHoldProbe):
    OFFSETS=(0,2,2,0,-2,-2,0)
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.relative_pending=[];self.relative_wire=[]
    def begin_stream_hold(self,d,now,source):
        require(d.get('offset_bins')==list(self.OFFSETS),'Relative position pattern changed')
        super().begin_stream_hold(d,now,source)
    def position_for(self,seq):
        require(type(seq)is int and 1<=seq<=self.COUNT,'Relative sequence outside fixed pattern')
        base=self.stream_hold['definition']['position']
        return struct.unpack('<f',struct.pack('<f',base+self.OFFSETS[seq-1]*POSITION_BIN))[0]
    def target_position_upper(self):
        if self.stream_hold is None:return super().target_position_upper()
        return max(self.position_for(i)for i in range(1,self.COUNT+1))
    def target_position_lower(self):
        if self.stream_hold is None:return super().target_position_lower()
        return min(self.position_for(i)for i in range(1,self.COUNT+1))
    def target_limits(self,q,v,current,ns,now):
        # Keep generic native fields and the original physical feedback limits.
        # Replace only the constant-target condition with this explicit pattern.
        MoveProof.target_limits(self,q,v,current,ns,now);self.last_target_ns=ns
        if self.first_target is None:return
        q0=struct.unpack('<fHH',bytes.fromhex(self.first_target))[0]
        h=self.stream_hold
        if h is None or ns*1e-9<h['definition']['start']:
            require(q==q0,'Relative wire changed before its plan');return
        require(q in {self.position_for(i)for i in range(1,self.COUNT+1)},'Relative wire position outside fixed pattern')
        self.relative_pending.append(dict(ns=ns,q=q,observed=now));self.join_relative_wire(now)
    def accept_setpoint(self,msg,now,ros_now_ns):
        super().accept_setpoint(msg,now,ros_now_ns);self.join_relative_wire(now)
    def join_relative_wire(self,now):
        h=self.stream_hold
        if h is None:return
        pending=[]
        for w in self.relative_pending:
            at=w['ns']*1e-9
            eligible=[s for s in h['samples']if -.001<=at-s['published']<=.03]
            matches=[s for s in eligible if s['message']['target']['position']==w['q']]
            if not matches:
                # Activation may still hold q0 before the first stream arrives.
                q0=h['definition']['position']
                if w['q']==q0 and at<=h['definition']['start']+.005 and not any(s['published']<=at for s in h['samples']):
                    self.relative_wire.append(dict(w,sequence=0));continue
                require(now-w['observed']<=.02,'Relative wire lacks observed source20ms');pending.append(w);continue
            source=max(matches,key=lambda s:s['sequence'])
            mature=[s['sequence']for s in h['samples']if at-s['published']>=.005]
            require(not mature or source['sequence']>=max(mature),'Relative wire follows an old source after5ms')
            self.relative_wire.append(dict(w,sequence=source['sequence'],published=source['published']))
        self.relative_pending=pending
    def relative_wire_complete(self):
        # Require both signed phases and the final actual return command.
        groups=({2,3},{5,6},{7})
        return not self.relative_pending and all(any(w['sequence']in group for w in self.relative_wire)for group in groups)
    def activation_deadlines(self,now):
        super().activation_deadlines(now);self.join_relative_wire(now)
    def completed_probe(self):
        result=super().completed_probe();self.join_relative_wire(self.fd*1e-9)
        require(self.relative_wire_complete(),'Relative command phases/return lack raw wire proof')
        return dict(result,relative_command_phases_proven=True,physical_motion_proven=False)
    def summary(self):
        return dict(super().summary(),relative_position_probe=True,offset_bins=list(self.OFFSETS),
                    relative_pending=deepcopy(self.relative_pending),relative_wire=deepcopy(self.relative_wire))
