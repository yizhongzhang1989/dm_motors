"""Opt-in fixed speed-Kp comparison with independent disabled raw readback."""
import struct

from native_witnessed_release_proof import WitnessedJointProof
from native_mode4_move_proof import require
from native_mode4_speed_gain import CANDIDATE


class SpeedGainWitness(WitnessedJointProof):
    def __init__(self,source):
        super().__init__(source)
        self.speed_gain_queries=[]
        self.speed_gain_replies=[]

    def frame(self,kind,can_id,data,ns,now):
        b=bytes(data)
        if b[:4]==bytes([3,0,51,25]):
            require(len(b)==8 and self.maintenance is not None
                    and self.fresh_off(now) and (self.armed_at is None or self.coff is not None),
                    'Speed gain read outside disabled maintenance')
            if kind=='TX':
                require(can_id==2047 and b[4:]==bytes(4),'Speed gain query route/value differs')
                self.speed_gain_queries.append(ns)
            else:
                require(kind=='RX'and can_id==0,'Speed gain response route differs')
                self.speed_gain_replies.append(dict(ns=ns,raw=struct.unpack('<I',b[4:])[0]))
            return
        super().frame(kind,can_id,b,ns,now)

    def verify_speed_gain(self,now):
        require(self.mode_writes,'Speed gain lacks mode preparation')
        start=self.mode_writes[-1]['ns']
        queries=[ns for ns in self.speed_gain_queries if ns>start]
        replies=[v for v in self.speed_gain_replies if v['ns']>start]
        require(len(queries)==len(replies)==1,'Speed gain requires one actual query/reply per mode preparation')
        q,r=queries[0],replies[0]
        require(q<r['ns'] and r['ns']-q<50_000_000 and 0<=now-r['ns']*1e-9<.5
                and r['raw']==CANDIDATE,'Speed gain raw readback differs or is stale')

    def arm(self,now,anchor):
        self.verify_speed_gain(now)
        super().arm(now,anchor)

    def end_maintenance(self,now):
        self.verify_speed_gain(now)
        super().end_maintenance(now)

    def summary(self):
        return dict(super().summary(),speed_proportional_comparison=True,speed_gain_expected=CANDIDATE,
                    speed_gain_queries=list(self.speed_gain_queries),speed_gain_replies=list(self.speed_gain_replies))
