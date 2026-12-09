"""Pure C MIT force-source/wire/STOP proof; requires a composite ABC supervisor."""
from copy import deepcopy
from native_a_damping_proof import DampingProof,FC,FD,ZERO,decode,require
import native_mit_force_plan as plan

class CForceProof(DampingProof):
    def __init__(self,source):
        super().__init__(source,3)
        self.damping=5;self.target=plan.target(1);self.codes=plan.codes(1);self.wire=plan.wire(1)
        self.force_plan=None;self.force_wire=[];self.emergency=False

    def begin(self,d,now):
        require(self.force_plan is None and self.fc_ns is not None and self.fd_ns is None,'Force plan outside unique activation')
        plan.validate_definition(d,self.source)
        require(now<=d['start']<=now+.01 and self.fc_ns*1e-9<=d['start']<=self.fc_ns*1e-9+.02,'Force plan start outside first20ms')
        require(self.latest is not None and self.latest['status']==1 and self.latest['ns']>=self.fc_ns and 0<=now-self.latest['ns']*1e-9<.02,'Force plan lacks current enabled feedback')
        self.force_plan=deepcopy(d)

    def source_message(self,msg,now,ros_now_ns):
        require(self.force_plan is not None,'C force source without plan')
        seq=msg['sequence'];expected=plan.target(seq)
        require(msg['target']==expected,'C force target differs from fixed source sequence')
        stamp=msg['header']['stamp'];published=now-(ros_now_ns-stamp['sec']*10**9-stamp['nanosec'])*1e-9
        due=self.force_plan['start']+(seq-1)*plan.PERIOD
        require(-.001<=published-due<=.005,'C force source outside fixed schedule')
        original=self.target
        try:
            self.target=expected
            super().source_message(msg,now,ros_now_ns)
        finally:self.target=original

    def stop_fence(self,now,emergency=False):
        super().stop_fence(now);self.emergency=self.emergency or emergency

    def frame(self,data,ns,now):
        d=bytes(data)
        if d in (FC,FD)or(d==ZERO and self.first_damping_ns is None):
            super().frame(d,ns,now)
            if d==FD and self.fc_ns is not None and not self.emergency:
                require(self.stop_at is not None and plan.HOLD_SECONDS<=(ns-self.fc_ns)*1e-9<=plan.STOP_DEADLINE,'C normal STOP outside declared force window')
            return
        require(len(d)==8 and ns>0 and 0<=now-ns*1e-9<.02,'C force wire metadata/age')
        require(self.arm_at is not None and self.fc_ns is not None and ns>self.fc_ns and self.fd_ns is None,'C force wire outside active interval')
        require(self.force_plan is not None and ns*1e-9>=self.force_plan['start']-.001,'C force wire before plan')
        p,v,k,kd,ff=decode(d);offset=ff-plan.BASE_FF
        require((p,v,k,kd)==(32767,2047,0,4095)and offset in plan.OFFSETS,'C force native tuple outside fixed plan')
        # Algebraic D+FF bound if internal servo velocity is within +/-0.1.
        # Delayed raw reports cannot prove this condition or hardware safety.
        effort=max(abs(5*(-50+v*100/4095-speed)+(-10+ff*20/4095))for speed in(-.1,.1))
        require(effort<=.8,'C full native effort outside0.8Nm')
        if self.first_damping_ns is None:self.first_damping_ns=ns
        self.last_wire_ns=ns;self.wire_count+=1
        self.pending_wire.append(dict(ns=ns,observed=now,offset=offset));self._join(now)

    def _join(self,now):
        pending=[]
        for w in self.pending_wire:
            at=w['ns']*1e-9
            matches=[s for s in self.sources if -.001<=at-s['published']<=plan.TTL and plan.offset(s['sequence'])==w['offset']]
            if not matches:
                require(now-w['observed']<=.02,'C wire lacks matching force source20ms');pending.append(w);continue
            source=max(matches,key=lambda s:s['sequence'])
            mature=[s['sequence']for s in self.sources if at-s['published']>=.005]
            require(not mature or source['sequence']>=max(mature),'C force wire follows stale source after5ms')
            self.force_wire.append(dict(w,sequence=source['sequence'],published=source['published']))
        self.pending_wire=pending

    def tick(self,now):
        super().tick(now)
        if self.fc_ns is not None and self.fd_ns is None:
            require(now-self.fc_ns*1e-9<=plan.STOP_DEADLINE,'C force independent STOP deadline960ms')
            require(self.force_plan is not None or now-self.fc_ns*1e-9<=.02,'C force plan missing20ms')
            if self.force_plan is not None and self.first_source is None:
                require(now-self.force_plan['start']<=.02,'C force source missing20ms')

    def complete_edges(self):
        return not self.pending_wire and set(plan.REQUIRED_EDGES)<=set(w['sequence']for w in self.force_wire)

    def completed(self):
        require(not self.emergency and self.fc_ns is not None and self.fd_ns is not None and self.off_ns is not None,'C force lacks normal raw STOP/off')
        require(plan.HOLD_SECONDS<=(self.fd_ns-self.fc_ns)*1e-9<=plan.STOP_DEADLINE and self.source_count==self.last_sequence==plan.COUNT and self.wire_count>=400,'C force timing/source/wire coverage incomplete')
        require(self.complete_edges(),'C force ramps/withdrawals/final damping lack raw proof')
        return dict(protocol_completed=True,actual_moving_withdrawal_proven=False)

    def summary(self):
        return dict(super().summary(),C_MIT_force=True,force_plan=deepcopy(self.force_plan),
                    force_wire=deepcopy(self.force_wire),emergency=self.emergency,
                    full_native_effort_bound=plan.summary()['full_native_effort_bound_Nm'])
