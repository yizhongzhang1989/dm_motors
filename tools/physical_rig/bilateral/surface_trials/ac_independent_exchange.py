"""Pure source-clock joins for read-only capability and finite operation proof."""
import copy
import math


def require(ok, message):
    if not ok:
        raise ValueError(message)


def source_clock(row, observed, max_age=.020):
    stamp,clock=row['source_stamp_ns'],row['source_now_ns']
    require(type(stamp)is int and type(clock)is int and 0<stamp<=clock
            and 0<=clock-stamp<round(max_age*1e9) and math.isfinite(observed),
            'Invalid/stale source message clock')
    return observed-(clock-stamp)*1e-9


def exchange(request, reply, fence, deadline, source_max_age=.020):
    """Callback order is independent; both messages must fit the same fixed fence."""
    if request is None or reply is None:
        return False
    q,r=request['row'],reply['row']
    require(source_max_age == .020 or
            source_max_age == .3 and q['kind'] == r['kind'] == 4,
            'Only read-only capabilities may use the startup source-clock budget')
    require(q['client_id']==r['client_id'] and q['request_id']==r['request_id']
            and q['kind']==r['kind'] and q['source_stamp_ns']<=r['source_stamp_ns'],
            'Source request/reply chronology or identity differs')
    published=source_clock(q,request['observed'],source_max_age)
    source_clock(r,reply['observed'],source_max_age)
    require(fence<=request['observed']<=deadline and fence<=reply['observed']<=deadline
            and published>=fence and r['success'] is True,'Operation reply outside fixed fence/deadline')
    return True


def expected_configuration(axis):
    return dict(control_rate=500.,state_rate=500.,feedback_timeout=.08 if axis==3 else .1,
                watchdog_timeout=.1 if axis==3 else .2,command_timeout=.12 if axis==3 else .25)


class Capabilities:
    def __init__(self,sources):
        self.sources=dict(sources);self.requests={};self.replies={};self.pairs={}

    def request(self,axis,row,now):
        if row['client_id']!=self.sources[axis]:
            return  # Other read-only capability queries cannot qualify this gate.
        require(axis not in self.requests and row['kind']==4 and row['valid_for']==.3
                and type(row['request_id'])is int and row['request_id']>0,'Repeated/invalid capability request')
        # This pre-ARM query is read-only and has a300ms request lifetime.
        # It is separate from the20ms live target/feedback and operation clocks.
        published=source_clock(row,now,.3)
        self.requests[axis]=dict(row=copy.deepcopy(row),observed=now,published=published)
        self.resolve(axis)

    def reply(self,axis,row,now):
        if row['client_id']!=self.sources[axis]:
            return
        require(axis not in self.replies and row['kind']==4,'Repeated/invalid capability reply')
        source_clock(row,now,.3)
        require(row['success'] is True and row['ready'] is True and row['simulated'] is False
                and row['name']=='motor_'+str(axis) and row['profile']=='j4310_v12' and row['backend']=='serial'
                and row['control_rate']==500. and 1 in row['modes']
                and all(row['configuration'][k]==v for k,v in expected_configuration(axis).items()),
                'Capability envelope differs on axis'+str(axis))
        self.replies[axis]=dict(row=copy.deepcopy(row),observed=now)
        self.resolve(axis)

    def resolve(self,axis):
        q,r=self.requests.get(axis),self.replies.get(axis)
        if q is None or r is None:
            return
        # Publication, unlike callback arrival, precedes the source reply.
        if exchange(q,r,q['published']-1e-9,q['published']+2.,source_max_age=.3):
            self.pairs[axis]=dict(request=copy.deepcopy(q),reply=copy.deepcopy(r),
                                  completed=max(q['observed'],r['observed']))

    def ready(self,now):
        return all(a in self.pairs and 0<=now-self.pairs[a]['completed']<1.5 for a in self.sources)

    def tick(self,now):
        for a,q in self.requests.items():
            require(a in self.pairs or now<=q['published']+2.,'Capability reply2s deadline')
        for a,r in self.replies.items():
            require(a in self.pairs or now<=r['observed']+.020,'Capability reply has no matching request')

    def report(self):
        return dict(sources=self.sources,pairs=copy.deepcopy(self.pairs))
