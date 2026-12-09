"""Finite pre-ARM evidence that each observer receives this control publisher.

Only capability queries are published. Three discovery batches are spread over
one second: graph discovery can precede actual receipt of a driver's replies.
The 1.5-second discovery bound remains inside the existing startup deadline.
Each incoming message still has a 0.3-second source-age limit. The original
capability checks run afterward, with their original clocks and20ms orphan
bound. A discovery receipt is never a substitute for those fresh checks.
This witness never authorizes a motor operation or fabricates reception.
"""
import copy
import math
from ac_independent_exchange import source_clock

MAX_BATCHES = 3
BATCH_INTERVAL = .500
MAX_SECONDS = 1.500
BASE_REQUEST = 10**9


def require(value, reason):
    if not value:
        raise ValueError(reason)


def probe_source(session):
    value=session+'_control_delivery'
    require(isinstance(session,str) and 16<=len(value)<=128
            and all(c.isascii()and(c.isalnum()or c in '_-.')for c in value),
            'Exact finite control-delivery source required')
    return value


class DeliveryWitness:
    def __init__(self, source):
        require(isinstance(source,str)and 16<=len(source)<=128,'Bound delivery source required')
        self.source=source
        self.seen={}
        self.identities=set()
        self.requests={}
        self.replies={}
        self.completed_receipt=None

    def observe(self, axis, row, now):
        require(row['client_id']==self.source and axis in (1,2,3),
                'Foreign delivery probe source/axis')
        request=row['request_id']
        require(type(request)is int and BASE_REQUEST<request<=BASE_REQUEST+3*MAX_BATCHES
                and (request-BASE_REQUEST-1)%3+1==axis,
                'Out-of-scope control-delivery probe identity')
        require(row['kind']==4 and row['valid_for']==.3 and row['operation']==0
                and row['write']is False and not row['addresses']and not row['raw_values'],
                'Control-delivery probe must be read-only capability query')
        if self.completed_receipt is not None:return
        require(request not in self.identities,'Duplicate delivery query callback')
        published=source_clock(row,now,.3)
        self.identities.add(request)
        self.requests[request]=dict(axis=axis,request_id=request,
            source_stamp_ns=row['source_stamp_ns'],observed=now,published=published)
        self.resolve(axis,request)

    def reply(self, axis, row, now):
        request=row['request_id']
        require(row['client_id']==self.source and axis in (1,2,3)
                and type(request)is int and BASE_REQUEST<request<=BASE_REQUEST+3*MAX_BATCHES
                and (request-BASE_REQUEST-1)%3+1==axis and row['kind']==4
                and row['success']is True and row['ready']is True,
                'Foreign/failed control-delivery reply')
        if self.completed_receipt is not None:return
        require(request not in self.replies,'Duplicate delivery reply callback')
        published=source_clock(row,now,.3)
        self.replies[request]=dict(axis=axis,request_id=request,
            source_stamp_ns=row['source_stamp_ns'],observed=now,published=published)
        self.resolve(axis,request)

    def resolve(self, axis, request):
        q,r=self.requests.get(request),self.replies.get(request)
        if q is None or r is None:return
        require(q['source_stamp_ns']<=r['source_stamp_ns'],
                'Control-delivery reply predates its request')
        self.seen.setdefault(axis,dict(q,observed=max(q['observed'],r['observed']),
            request_observed=q['observed'],reply_observed=r['observed'],
            reply_stamp_ns=r['source_stamp_ns']))

    def receipt(self, now):
        if self.completed_receipt is not None:return copy.deepcopy(self.completed_receipt)
        if set(self.seen)!={1,2,3}:
            return None
        require(all(0<=now-v[k]<MAX_SECONDS for v in self.seen.values()for k in ('request_observed','reply_observed')),
                'Control-delivery witness expired')
        self.completed_receipt=dict(source=self.source,at=now,seen={str(a):dict(v)for a,v in self.seen.items()})
        return copy.deepcopy(self.completed_receipt)


def validate_receipt(value, source, sent, now):
    if value is None:
        return False
    require(value['source']==source and set(value['seen'])=={'1','2','3'}
            and math.isfinite(value['at'])and 0<=now-value['at']<MAX_SECONDS,
            'Foreign/stale control-delivery receipt')
    known={(v['axis'],v['request_id']):v for v in sent}
    for axis,row in value['seen'].items():
        require(row['axis']==int(axis),'Delivery receipt axis differs')
        key=(int(axis),row['request_id'])
        require(key in known,'Unpublished query cannot establish delivery')
        q=known[key]
        require(row['source_stamp_ns']==q['source_stamp_ns']
                and all(math.isfinite(row[k])for k in ('observed','published','request_observed','reply_observed'))
                and type(row['reply_stamp_ns'])is int and row['reply_stamp_ns']>=row['source_stamp_ns']
                and row['observed']==max(row['request_observed'],row['reply_observed'])
                and 0<row['published']<=row['observed']
                and row['observed']-row['published']<MAX_SECONDS
                and q['sent']<=row['observed']<=value['at']<=now
                and all(q['sent']<=row[k]<=value['at']and now-row[k]<MAX_SECONDS for k in ('request_observed','reply_observed')),
                'Delivery receipt does not bind the actual sent query')
    return True


def establish(*,source,publish,pump,own_receipt,peer_receipts,deadline,clock):
    started=clock();end=min(deadline,started+MAX_SECONDS)
    require(math.isfinite(deadline)and started<end,'Original startup deadline expired')
    sent=[];batches=0
    while True:
        now=clock()
        require(now<end,'Control request delivery not established before fixed startup deadline')
        if batches<MAX_BATCHES and now>=started+batches*BATCH_INTERVAL:
            for axis in (1,2,3):
                row=publish(axis)
                require(row['source']==source and row['axis']==axis
                        and row['request_id']==BASE_REQUEST+3*batches+axis,
                        'Unexpected control-delivery publication identity')
                sent.append(row)
            batches+=1
        pump()
        now=clock();require(now<end,'Control delivery observation exceeded fixed deadline')
        receipts=dict(peer_receipts(),parent=own_receipt(now))
        require(set(receipts)=={'parent','monitor','recorder'},'Three independent delivery roles required')
        if all(validate_receipt(v,source,sent,now)for v in receipts.values()):
            return dict(passed=True,started=started,finished=now,deadline=end,
                original_startup_deadline=deadline,batches=batches,queries=sent,
                receipts=receipts,maximum_batches=MAX_BATCHES,maximum_seconds=MAX_SECONDS,
                original_capability_gate_still_required=True,motion_admission=False)
