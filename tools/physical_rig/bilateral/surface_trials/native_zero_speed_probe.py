"""80 ms stationary reference observation with C speed Ki=0 and Kp=0 or original.

Diagnostic only. A keeps D3; B stays disabled. Original physical bounds apply.
No inference about cleared internal integrator state is made.
"""
import struct
from native_ac_damped_release_proof import JointProof
from native_mode4_move_proof import require,FD

class ZeroSpeedProbe(JointProof):
    HOLD_SECONDS=.08
    STOP_DEADLINE=.10

    def __init__(self,source,*,speed_gain_raw=0):
        require(type(speed_gain_raw) is int and speed_gain_raw in (0,997444414),"Unsupported stationary speed gain")
        self.speed_gain_raw=speed_gain_raw
        super().__init__(source,3)
        self.speed_gain_queries=[];self.speed_gain_replies=[];self.probe_terminal=None

    def task_contract(self):
        return dict(distance=0.,max_velocity=.01,max_acceleration=.05,velocity_limit=.02)

    def begin_release(self,*args,**kwargs):
        raise RuntimeError('Zero-speed-gain probe cannot become a force-release trial')

    def frame(self,kind,can_id,data,ns,now):
        b=bytes(data)
        if b[:4]==bytes([3,0,51,25]):
            require(len(b)==8 and self.maintenance is not None and self.fresh_off(now)
                    and(self.armed_at is None or self.coff is not None),'Zero-Kp read outside disabled maintenance')
            if kind=='TX':
                require(can_id==2047 and b[4:]==bytes(4),'Zero-Kp query route/value differs')
                self.speed_gain_queries.append(ns)
            else:
                require(kind=='RX'and can_id==0,'Zero-Kp reply route differs')
                self.speed_gain_replies.append(dict(ns=ns,raw=struct.unpack('<I',b[4:])[0]))
            return
        super().frame(kind,can_id,b,ns,now)
        if kind=='TX'and can_id==771 and b==FD and self.fc is not None and self.failure is None:
            require(self.HOLD_SECONDS<= (self.fd-self.fc)*1e-9 <=self.STOP_DEADLINE,
                    'Zero-Kp probe STOP outside80..100ms')

    def target_limits(self,q,v,current,ns,now):
        require((v,current)==(2,600),'Zero-Kp probe velocity/current changed')
        if self.first_target is not None:
            held=struct.unpack('<fHH',bytes.fromhex(self.first_target))[0]
            require(q==held,'Zero-Kp probe position advanced instead of holding')
        super().target_limits(q,v,current,ns,now)

    def accept_task(self,request,now,source):
        require(self.first_target is not None,'Zero-Kp hold lacks actual activation target')
        held=struct.unpack('<fHH',bytes.fromhex(self.first_target))[0]
        require(request['task']['target']['position']==held,'Zero-Kp task changes activation target')
        super().accept_task(request,now,source)

    def note_task_event(self,event,now):
        if event['state']==1:
            require(self.probe_terminal is None,'Task feedback after zero-probe termination')
            return
        require(event['state']==3 and not event['result']['success'] and event['result']['message']=='STOP requested',
                'Unexpected zero-probe task termination')
        require(self.fc is not None,'Zero-probe termination before activation')
        if self.failure is None:
            require(self.HOLD_SECONDS<=now-self.fc*1e-9<=self.STOP_DEADLINE+.05,
                    'Zero-probe task termination outside STOP interval')
        if self.probe_terminal is not None:
            require(event==self.probe_terminal['event'],'Conflicting zero-probe task termination')
        else:self.probe_terminal=dict(event=event,at=now)

    def verify_speed_gain(self,now):
        require(self.mode_writes,'Zero-Kp lacks mode preparation')
        start=self.mode_writes[-1]['ns'];qq=[n for n in self.speed_gain_queries if n>start];rr=[r for r in self.speed_gain_replies if r['ns']>start]
        require(len(qq)==len(rr)==1,'Zero-Kp requires one raw query/reply per mode preparation')
        q,r=qq[0],rr[0]
        require(q<r['ns'] and r['ns']-q<50_000_000 and 0<=now-r['ns']*1e-9<.5 and r['raw']==self.speed_gain_raw,
                'Zero-Kp raw readback differs or is stale')

    def arm(self,now,anchor):
        self.verify_speed_gain(now);super().arm(now,anchor)

    def end_maintenance(self,now):
        self.verify_speed_gain(now);super().end_maintenance(now)

    def pending_stop_state(self,d,now):
        # A STOP transition may be published before its raw CAN callback.
        # This is only pending evidence; raw STOP and task termination must join.
        return (self.failure is None and self.fc is not None and self.fd is None
                and self.HOLD_SECONDS<=now-self.fc*1e-9<=self.STOP_DEADLINE
                and d['mode']==4 and d['phase']==3 and d['status']==1
                and not any(d[k]for k in ('host_fault','device_fault','output_inhibited','target_active','task_active','active_source','error')))

    def activation_deadlines(self,now):
        super().activation_deadlines(now)
        if self.probe_terminal is not None and self.fd is None:
            require(now-self.probe_terminal['at']<=.01,'Zero-probe task termination lacks raw STOP within10ms')
        if self.armed_at is not None and self.fc is None:
            require(now-self.armed_at<=.15,'Zero-Kp activation preparation deadline150ms')
        if self.fc is not None and self.fd is None:
            require(now-self.fc*1e-9<=self.STOP_DEADLINE,'Zero-Kp independent STOP deadline100ms')

    def completed_probe(self):
        require(self.failure is None and self.fc is not None and self.fd is not None and self.coff is not None,
                'Zero-Kp probe lacks fault-free STOP/off')
        require(self.HOLD_SECONDS<=(self.fd-self.fc)*1e-9<=self.STOP_DEADLINE
                and self.task_id is not None and self.task_seen_at is not None and self.targets_after>=20
                and self.probe_terminal is not None and abs(self.probe_terminal['at']-self.fd*1e-9)<=.01,
                'Zero-Kp probe coverage incomplete')
        return dict(completed=True,duration_s=(self.fd-self.fc)*1e-9,stationary_target=self.first_target,
                    targets_after=self.targets_after,physical_qualification=False)

    def summary(self):
        return dict(super().summary(),zero_speed_probe=True,speed_gain_expected=self.speed_gain_raw,
                    speed_gain_queries=list(self.speed_gain_queries),speed_gain_replies=list(self.speed_gain_replies),probe_terminal=self.probe_terminal)
