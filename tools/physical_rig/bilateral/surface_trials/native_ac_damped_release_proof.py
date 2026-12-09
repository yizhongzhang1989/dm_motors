"""Joint admission: finite A damping, C's existing short KI=0 release, B disabled.

The raw bounds and C release proof remain inherited. Normal shutdown retains
A damping for five seconds after C's raw disabled confirmation. Any fault
requires immediate explicit STOP on both axes; A's MIT TTL is neutral-only.
"""
from native_mode4_release_proof import ReleaseProof
from native_mode4_move_proof import require,FD
from native_a_damping_proof import DampingProof


class JointProof(ReleaseProof):
    def __init__(self,source,damping=1,moving=False):
        super().__init__(1.2)
        self.a=DampingProof(source,damping)
        self.configure_integral_comparison()
        if moving:
            require(damping==3,'Moving joint release requires the D3 diagnostic profile')
            self.configure_moving_release()

    def configure_velocity_comparison(self):
        raise RuntimeError('Joint damping keeps original0.1rad/s bounds')

    def configure_endpoint_dwell(self):
        raise RuntimeError('Joint damping keeps original release without extra dwell')

    def enabled_allowed(self,axis):
        return self.armed_at is not None and axis in(1,3)

    def arm(self,now,anchor):
        super().arm(now,anchor)
        self.a.arm(now)

    def a_tail_ready(self,now):
        return (self.failure is None and self.coff is not None and now-self.coff*1e-9>=5.
            and self.fresh(now) and self.latest[1]['status']==1
            and self.latest[2]['status']==self.latest[3]['status']==0
            and self.a.fd_ns is None and self.a.last_source is not None and now-self.a.last_source<=.02
            and self.a.last_wire_ns is not None and now-self.a.last_wire_ns*1e-9<=.02)

    def seal_a(self,now,normal=False):
        if normal:require(self.a_tail_ready(now),'A STOP lacks independent five-second damped C-off tail')
        if self.a.arm_at is not None:self.a.stop_fence(now)

    def frame(self,kind,can_id,data,ns,now):
        d=bytes(data)
        if kind=='TX' and can_id==1:
            if d==FD and not self.watching and self.armed_at is None:return
            require(self.maintenance is None or d==FD,'A command during disabled maintenance')
            self.a.frame(d,ns,now)
            if d==FD and self.a.fc_ns is not None and self.failure is None:
                require(self.coff is not None and ns-self.coff>=5_000_000_000
                    and self.a.stop_at is not None,'Unexpected/early A STOP during joint trial')
            return
        if kind=='TX' and can_id==0x303 and d!=FD and self.fc is None:
            require(self.a.prepared(now),'C activation before independently confirmed A damping')
        super().frame(kind,can_id,d,ns,now)
        if kind=='RX' and can_id==0 and len(d)==8 and d[0]&15==1:
            if not(d[0]==1 and d[1]==0 and d[2]in(51,85)):
                if self.watching or 0<=now-ns*1e-9<.02:self.a.feedback(ns,d[0]>>4,now)

    def tick(self,now):
        super().tick(now)
        self.a.tick(now)
        if self.armed_at is not None and self.failure is None and self.a.fd_ns is not None:
            require(self.coff is not None and self.a.fd_ns-self.coff>=5_000_000_000,
                    'A damping ended before C-off plus5s')

    def summary(self):
        return dict(super().summary(),a_damping=self.a.summary(),joint_damping=True)
