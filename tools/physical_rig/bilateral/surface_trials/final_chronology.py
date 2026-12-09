"""Join final sampled feedback to actual CAN and source withdrawal chronology.

The host target flag is not sampled with position. At most two such rows may
be proved from independent wire evidence. All evidence must be available by
the original end+4ms deadline; acquisition must meet the existing 20ms native
freshness ceiling. No action, time extension, or physical-limit exemption.
"""
from collections import deque
import copy
import math
from source_clock_interval import publication_interval, overlaps

ZERO = '7fff7ff0000007ff'


class FinalSampleChronology:
    def __init__(self, identity):
        self.identity = dict(identity)
        self.rx = deque(maxlen=128)
        self.tx = deque(maxlen=256)
        self.rows = []
        self.failure = None

    @staticmethod
    def valid_frame(frame):
        return (frame['length']==8 and len(frame['data'])>=8
                and not any(frame[k] for k in ('fd','error','extended','rtr')))

    def record_rx(self, frame, now):
        if not self.valid_frame(frame) or frame['can_id']!=self.identity['master_id']:
            return
        data=bytes(frame['data'][:8])
        if data[0]&15!=3 or data[1]==0 and data[2] in (0x33,0x55,0xaa):
            return
        self.rx.append(dict(time=frame['received_steady']*1e-9,observed=now,data=data.hex()))

    def record_tx(self, frame, now):
        if self.valid_frame(frame) and frame['can_id']==3:
            self.tx.append(dict(time=frame['received_steady']*1e-9,observed=now,
                                data=bytes(frame['data'][:8]).hex()))

    def eligible(self, proof, row, now, previous_sequence):
        if proof.failure or proof.plan_started is None or previous_sequence is None:
            return False
        end=proof.plan_started+26.
        return (all(math.isfinite(x) for x in (now,row['receive_time']))
                and proof.plan_started<=row['receive_time']<end<=now<=end+.004
                and 0<=now-row['receive_time']<.020 and row['motor_id']==3
                and row['target_active'] is False and row['applied_target_sequence']==0)

    def accept(self, proof, row, now, previous_sequence):
        if self.failure or len(self.rows)>=2 or not self.eligible(proof,row,now,previous_sequence):
            self.failure='Final host-state sample lacks bounded chronology admission'
            return 'stop'
        if self.rows and (row['feedback_count']!=self.rows[-1]['sample']['feedback_count']+1
                         or row['receive_time']<=self.rows[-1]['sample']['receive_time']):
            self.failure='Nonconsecutive final host-state samples'
            return 'stop'
        self.rows.append(dict(sample=copy.deepcopy(row),callback=now,evidence=None))
        return self.resolve(proof,now)

    def prove(self, proof, entry, now):
        end=proof.plan_started+26.; row=entry['sample']; rx=row['receive_time']
        req,ack=proof.neutral_request,proof.neutral_reply
        if proof.failure or not req or not ack:
            return None
        if not (req.get('client_id')==ack.get('client_id')==proof.sources[3]
                and req.get('kind')==ack.get('kind')==2 and req.get('operation')==10
                and req.get('request_id')==ack.get('request_id')==1<<62
                and req.get('valid_for')==.05 and ack.get('success') is True
                and end<=req['observed_at']<=min(now,end+.004)
                and end<=ack['observed_at']<=min(now,end+.004)):
            return None
        # Callback entry precedes conversion work and the paired clock sample.
        # Subtracting the later ROS age from callback entry invents an earlier
        # publication (AB484: 12us before end despite a timely paired interval).
        try:
            interval=publication_interval(req)
            clock_seen=req['source_clock_after_ns']*1e-9
            clock_ok=(req['source_stamp_ns']<=ack['source_stamp_ns']
                      and clock_seen<=min(now,end+.004))
        except (KeyError, TypeError, ValueError):
            return None
        if not clock_ok:
            return None
        matching=[r for r in self.rx if abs(r['time']-rx)<=1e-9]
        if len(matching)!=1 or matching[0]['observed']>min(now,end+.004):
            return None
        raw=matching[0]; b=bytes.fromhex(raw['data']); i=self.identity
        if b[0]>>4!=1:
            return None
        values=dict(native_position=-i['pmax']+int.from_bytes(b[1:3],'big')*2*i['pmax']/65535,
                    velocity=i['direction']*(-i['vmax']+((b[3]<<4)|(b[4]>>4))*2*i['vmax']/4095),
                    torque=i['direction']*(-i['tmax']+((b[4]&15)<<8|b[5])*2*i['tmax']/4095))
        if not (all(math.isfinite(row[k]) and abs(v-row[k])<=1e-9 for k,v in values.items())
                and row['mos_temperature']==b[6] and row['rotor_temperature']==b[7]):
            return None
        before=[t for t in self.tx if t['time']<=rx]
        if not before:
            return None
        active=before[-1]
        # The existing C26Proof checks every nonzero tuple against the selected
        # plan envelope; here it must be fresh and still present at this sample.
        if not (0<=rx-active['time']<.020 and active['data']!=ZERO
                and not active['data'].startswith('ffffffffffffff')):
            return None
        zero=[t for t in self.tx if rx<=t['time'] and t['data']==ZERO]
        if not zero:
            return None
        first=zero[0]
        if not (end<=first['time']<=end+.004
                and overlaps(interval,end,first['time'])
                and first['observed']<=min(now,end+.004)
                and proof.neutral_first==first['time']):
            return None
        if any(t['data'].startswith('ffffffffffffff')
               for t in self.tx if rx<=t['time']<=first['time']):
            return None
        published=(interval['lower']+interval['upper'])/2
        return dict(raw=raw,active_tx=active,first_zero=first,source_publication=published,
                    source_publication_interval=interval,
                    source_request_seen=req['observed_at'],source_ack_seen=ack['observed_at'],
                    proved_at=now)

    def resolve(self, proof, now):
        if self.failure:
            return 'stop'
        if not self.rows:
            return 'none'
        end=proof.plan_started+26.
        if proof.failure:
            self.failure='Underlying source/plan proof failed'
            return 'stop'
        for entry in self.rows:
            if entry['evidence'] is None and now<=end+.004:
                entry['evidence']=self.prove(proof,entry,now)
        if all(r['evidence'] is not None for r in self.rows):
            return 'confirmed'
        if now>=end+.004:
            self.failure='Final sample chronology unproved at original 4ms deadline'
            return 'stop'
        return 'pending'

    def report(self):
        return dict(rows=copy.deepcopy(self.rows),failure=self.failure,
                    scope='At most two mixed-clock host metadata rows; same-packet raw enabled feedback and valid prior C tuple, no early zero/FD, exact source NEUTRAL and ACK plus actual zero observed by end+4ms; original physical guards still apply.')
