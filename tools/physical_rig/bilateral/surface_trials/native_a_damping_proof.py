"""Finite A MIT damping component for a future joint A/C supervisor.

No ROS or motor I/O. The composite must supply raw A feedback, independently
observe the source, enforce all-axis limits and authorize the enable fence.
This module cannot authorize C motion or claim physical passivity.
"""
from copy import deepcopy
import math

FC=bytes([255]*7+[252])
FD=bytes([255]*7+[253])
# Current broker compensates A's requested-minus-decoded FF. Request the
# decoded code itself: the old half-bin request makes that broker alternate
# 2050/2051 and destroys the constant zero-bias tuple.
TARGET=dict(mode=1,position=0.,velocity=0.,kp=0.,kd=819.5*5/4095,
            torque=2050*20/4095-10,velocity_limit=0.,current_ratio=0.)
CODES=(32767,2047,0,819,2050)
WIRE=bytes.fromhex('7fff7ff000333802')
ZERO=bytes.fromhex('7fff7ff0000007ff')
PERIOD=.01
TTL=.03
MAX_ACTIVE=7.


def require(ok,message):
    if not ok:raise RuntimeError(message)


def damping_profile(damping=1):
    """Only the two bounded diagnostic profiles with exact native bias cancellation."""
    require(type(damping) in (int,float) and damping in (1,3),'Unsupported A damping profile')
    kd,ff={1:(819,2050),3:(2457,2055)}[damping]
    target=dict(TARGET,kd=(kd+.5)*5/4095,torque=ff*20/4095-10)
    wire=bytes([0x7f,0xff,0x7f,0xf0,0,kd>>4,((kd&15)<<4)|(ff>>8),ff&255])
    return dict(damping=damping,target=target,codes=(32767,2047,0,kd,ff),wire=wire)


def decode(data):
    d=bytes(data);require(len(d)==8,'A MIT frame length')
    return ((d[0]<<8)|d[1],(d[2]<<4)|(d[3]>>4),((d[3]&15)<<8)|d[4],
            (d[5]<<4)|(d[6]>>4),((d[6]&15)<<8)|d[7])


class DampingProof:
    def __init__(self,source,damping=1):
        require(isinstance(source,str)and source,'A damping source missing')
        profile=damping_profile(damping)
        self.damping=profile['damping'];self.target=profile['target'];self.codes=profile['codes'];self.wire=profile['wire']
        self.source=source;self.arm_at=None;self.fc_ns=None;self.fd_ns=None;self.off_ns=None
        self.first_damping_ns=None;self.last_wire_ns=None;self.last_source=None;self.first_source=None
        self.last_sequence=0;self.source_count=0;self.wire_count=0;self.latest=None;self.stop_at=None
        self.sources=[];self.pending_wire=[];self.zero_frames=0

    def arm(self,now):
        require(self.arm_at is None and math.isfinite(now),'Repeated/invalid A arm')
        self.arm_at=now

    def stop_fence(self,now):
        require(self.arm_at is not None and math.isfinite(now)and now>=self.arm_at,'A stop before arm')
        if self.stop_at is None:self.stop_at=now

    def source_message(self,msg,now,ros_now_ns):
        require(self.arm_at is not None,'A source before arm')
        require(msg['client_id']==self.source and msg['token']=='' and msg['request_id']==0
            and msg['valid_for']==TTL and not msg['hold_until_lease_expiry'],'A source/TTL/token contract')
        require(type(msg['sequence'])is int and msg['sequence']==self.last_sequence+1
            and msg['sequence']<=700,'A source sequence/capacity')
        require(all(msg['target'][k]==v for k,v in self.target.items()),'A damping target changed')
        stamp=msg['header']['stamp'];stamp_ns=stamp['sec']*10**9+stamp['nanosec']
        age=(ros_now_ns-stamp_ns)*1e-9;require(0<=age<=.02,'A source timestamp stale/future')
        published=now-age
        require(self.arm_at-.001<=published<=self.arm_at+MAX_ACTIVE,'A source outside finite epoch')
        require(self.last_source is None or published>self.last_source,'A source clock did not advance')
        if self.first_source is not None:
            due=self.first_source+(msg['sequence']-1)*PERIOD
            require(-.001<=published-due<=.01,'A source left fixed100Hz schedule')
        require(self.stop_at is None or published<=self.stop_at+.001,'A source published after stop fence')
        require(self.fd_ns is None or published<=self.fd_ns*1e-9,'A source published after FD')
        if self.first_source is None:self.first_source=published
        self.last_source=published;self.last_sequence=msg['sequence'];self.source_count+=1
        self.sources.append(dict(sequence=msg['sequence'],published=published,observed=now,stamp_ns=stamp_ns))
        self.sources=[v for v in self.sources if v['published']>=published-.08]
        self._join(now)

    def frame(self,data,ns,now):
        d=bytes(data);require(len(d)==8 and ns>0 and 0<=now-ns*1e-9<.02,'A wire metadata/age')
        if d==FD:
            if self.fc_ns is not None and self.fd_ns is None:
                require(ns>self.fc_ns,'A FD precedes FC');self.fd_ns=ns
            return # Repeated STOP remains allowed; never resumes output.
        require(self.arm_at is not None and ns*1e-9>=self.arm_at,'A output before arm')
        require(self.fd_ns is None,'A output after FD')
        if d==FC:
            require(self.fc_ns is None and ns*1e-9-self.arm_at<=.05,'Repeated/late A enable')
            self.fc_ns=ns;return
        if d==ZERO and self.first_damping_ns is None:
            require(ns*1e-9-self.arm_at<=.05,'A startup neutral exceeded50ms')
            self.zero_frames+=1;return
        require(d==self.wire and decode(d)==self.codes,'A native damping tuple changed')
        require(self.fc_ns is not None and ns>self.fc_ns,'A damping before FC')
        if self.first_damping_ns is None:self.first_damping_ns=ns
        self.last_wire_ns=ns;self.wire_count+=1
        self.pending_wire.append(dict(ns=ns,observed=now));self._join(now)

    def _join(self,now):
        pending=[]
        for wire in self.pending_wire:
            t=wire['ns']*1e-9
            matches=[v for v in self.sources if -.001<=t-v['published']<=.05]
            if not matches:
                require(now-wire['observed']<=.02,'A wire lacks observed live source20ms')
                pending.append(wire)
        self.pending_wire=pending

    def feedback(self,ns,status,now):
        require(ns>0 and 0<=now-ns*1e-9<.02 and status in(0,1),'A feedback metadata/status')
        require(self.latest is None or ns>self.latest['ns'],'A feedback clock did not advance')
        if self.arm_at is not None and self.latest is not None:
            require(ns-self.latest['ns']<=20000000,'A raw feedback gap exceeded20ms')
        require(status==0 or self.arm_at is not None,'A enabled without arm')
        require(not(status==1 and self.off_ns is not None),'A re-enabled after off')
        self.latest=dict(ns=ns,status=status)
        if status==0 and self.fd_ns is not None and ns>=self.fd_ns and self.off_ns is None:self.off_ns=ns

    def prepared(self,now):
        return (self.fc_ns is not None and self.first_damping_ns is not None and not self.pending_wire
            and self.last_source is not None and 0<=now-self.last_source<=.02
            and self.latest is not None and self.latest['status']==1 and self.latest['ns']>=self.fc_ns
            and 0<=now-self.latest['ns']*1e-9<.02
            and now-self.arm_at<=.08 and self.fd_ns is None)

    def tick(self,now):
        self._join(now)
        if self.arm_at is None:return
        if self.off_ns is None:require(now-self.arm_at<=MAX_ACTIVE,'A total activation deadline7s')
        if self.fc_ns is None:require(now-self.arm_at<=.05,'A FC missing50ms')
        elif self.fd_ns is None:
            require(self.first_source is not None or now-self.fc_ns*1e-9<=.05,'A source missing50ms')
            # The current MIT driver neutralizes on TTL; it does not send FD.
            # Loss requires an external STOP before the30ms source expires.
            if self.last_source is not None and self.stop_at is None:
                require(now-self.last_source<=.02,'A source missing20ms; explicit STOP required')
            if self.stop_at is not None:require(now-self.stop_at<=.05,'A explicit stop FD missing50ms')
        if self.fd_ns is not None and self.off_ns is None:require(now-self.fd_ns*1e-9<=.05,'A disabled feedback missing50ms')
        require(self.latest is not None and 0<=now-self.latest['ns']*1e-9<.02,'A raw feedback missing20ms')
        if self.first_damping_ns is not None and self.fd_ns is None and self.stop_at is None:
            require(0<=now-self.last_wire_ns*1e-9<=.02,'A damping dispatch missing20ms')

    def closed(self,now):
        self.tick(now)
        require(self.fc_ns is not None and self.fd_ns is not None and self.off_ns is not None,'A closure incomplete')
        require(self.latest['status']==0 and 0<=now-self.latest['ns']*1e-9<.02,'A final disabled feedback stale')
        require(not self.pending_wire and self.wire_count>0 and self.source_count>0,'A source/wire proof incomplete')
        return self.summary()

    def summary(self):
        return deepcopy(dict(source=self.source,damping=self.damping,native_codes=self.codes,wire=self.wire.hex(),
            arm_at=self.arm_at,fc_ns=self.fc_ns,fd_ns=self.fd_ns,off_ns=self.off_ns,
            first_damping_ns=self.first_damping_ns,last_wire_ns=self.last_wire_ns,last_source=self.last_source,
            source_count=self.source_count,wire_count=self.wire_count,zero_frames=self.zero_frames,
            stop_at=self.stop_at,pending_wire=self.pending_wire,latest=self.latest,physical_passivity_proven=False))
