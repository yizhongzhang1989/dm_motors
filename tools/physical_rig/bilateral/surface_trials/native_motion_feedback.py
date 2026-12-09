"""Join native per-frame MotorFeedback to raw CAN without periodic State.

This supplies measured samples, not source ownership or actuation admission.
The caller must retain its independent source, wire, mode and physical guards.
"""
from collections import deque
import copy
import math

BIN = 25/65535


class MotionFeedback:
    def __init__(self):
        self.raw = {a:{} for a in (1,3)}
        self.pending = {a:{} for a in (1,3)}
        self.history = {a:deque(maxlen=512) for a in (1,3)}
        self.last_count = {a:None for a in (1,3)}
        self.last_ns = {a:None for a in (1,3)}
        self.coordinate_offsets = {}

    @staticmethod
    def require(value, reason):
        if not value:raise ValueError(reason)

    def observe_raw(self, axis, ns, data, now):
        self.require(axis in self.raw and type(ns)is int and ns>0,'Invalid raw identity')
        b=bytes(data)
        self.require(len(b)==8 and b[0]&15==axis and b[0]>>4 in(0,1),'Invalid raw axis/status')
        self.require(not(b[0]in(1,3)and b[1]==0 and b[2]in(51,85)),'Register reply is not motion feedback')
        self.require(math.isfinite(now) and -1e-9<=now-ns*1e-9<=.02,'Raw acquisition stale/future')
        old=self.raw[axis].get(ns)
        self.require(old is None or old==b,'Conflicting raw frame')
        self.raw[axis][ns]=b
        self._join(axis,now)

    def observe_feedback(self, axis, message, now):
        self.require(axis in self.pending and message['motor_id']==axis,'Native feedback identity differs')
        self.require(type(message['feedback_count'])is int and message['feedback_count']>0,'Invalid native counter')
        self.require(all(type(message[k])in(int,float)and math.isfinite(message[k]) for k in
            ('receive_time','position','native_position','absolute_position','velocity','torque')),'Nonfinite native feedback')
        self.require(type(message['position_wraps'])is int and type(message['target_active'])is bool
                     and message['absolute_position_valid']is True,'Invalid native coordinate/target metadata')
        self.require(math.isfinite(now) and 0<=now-message['receive_time']<=.02,'Native feedback stale/future')
        count=message['feedback_count'];last=self.last_count[axis]
        self.require(last is None or count>last,'Native counter repeated/regressed')
        self.require(count not in self.pending[axis],'Repeated pending native counter')
        self.pending[axis][count]=(copy.deepcopy(message),now)
        self._join(axis,now)

    def _join(self, axis, now):
        for count in sorted(self.pending[axis]):
            v,arrived=self.pending[axis][count];wanted=round(v['receive_time']*1e9)
            matches=[ns for ns in (wanted-1,wanted,wanted+1) if ns in self.raw[axis]]
            if not matches:break
            self.require(len(matches)==1,'Ambiguous raw/native timestamp')
            ns=matches[0];b=self.raw[axis][ns];last=self.last_count[axis]
            self.require(last is None or count==last+1,'Native motion feedback counter gap')
            self.require(self.last_ns[axis]is None or ns>self.last_ns[axis],'Native acquisition clock regressed')
            q=-12.5+((b[1]<<8)|b[2])*BIN
            vel=-50+((b[3]<<4)|(b[4]>>4))*100/4095
            torque=-10+(((b[4]&15)<<8)|b[5])*20/4095
            self.require(abs(v['native_position']-q)<1e-11 and abs(v['velocity']-vel)<1e-11
                         and abs(v['torque']-torque)<1e-11,'Native feedback does not match raw codec')
            self.require(abs(v['position']-v['absolute_position'])<1e-11,'Expected direction1/software offset0')
            offset=v['absolute_position']-v['native_position']-25*v['position_wraps']
            if axis not in self.coordinate_offsets:self.coordinate_offsets[axis]=offset
            self.require(abs(offset-self.coordinate_offsets[axis])<1e-10,'Existing native coordinate offset changed')
            self.history[axis].append(dict(receive_time=ns*1e-9,feedback_count=count,position=v['position'],
                absolute_position_valid=True,target_active=v['target_active'],_raw=list(b),_status=b[0]>>4,
                joined_at=now,feedback_arrived=arrived))
            self.last_count[axis]=count;self.last_ns[axis]=ns
            del self.pending[axis][count]
        self.tick(now)

    def tick(self, now):
        self.require(math.isfinite(now),'Invalid observation clock')
        for axis in (1,3):
            self.require(all(now-arrived<=.02 for _,arrived in self.pending[axis].values()),
                         'Native feedback missing matching raw frame20ms')
            self.raw[axis]={ns:v for ns,v in self.raw[axis].items()if now-ns*1e-9<=.3}
            self.require(len(self.raw[axis])<=512 and len(self.pending[axis])<=64,'Motion observation capacity exceeded')

    def snapshot(self, since=None):
        if since is not None:self.require(math.isfinite(since),'Invalid snapshot boundary')
        # _join creates a fixed scalar-only row plus the raw byte list. Copy
        # that list explicitly; recursive copying on the4ms ACK path is wasteful.
        return {axis:[dict(r,_raw=list(r['_raw']))for r in rows if since is None or r['receive_time']>=since]
                for axis,rows in self.history.items()}
