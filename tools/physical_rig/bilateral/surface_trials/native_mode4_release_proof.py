"""Independent finite current withdrawal proof, including actual source messages."""
from copy import deepcopy
import math,struct
from native_mode4_move_proof import MoveProof,require
import native_mode4_release_plan as plan


class ReleaseProof(MoveProof):
    def __init__(self,duration=1.2):
        super().__init__(duration);self.release=None;self.last_target_ns=None;self.endpoint_dwell=0.
        self.moving_release=False;self.target_history=[]

    def configure_moving_release(self):
        require(self.duration==1.2 and self.integral_expected==0 and self.armed_at is None
                and self.endpoint_dwell==0 and not self.moving_release
                and self.velocity_limits=={1:.1,2:.1,3:.1},'Moving release requires original short KI=0 bounds')
        self.moving_release=True

    @property
    def handover_delay(self):
        return plan.MOVING_START if self.moving_release else 1.12+self.extra

    def release_position(self,sequence):
        return plan.moving_position(self.release['definition'],sequence)if self.moving_release else self.endpoint

    def release_current(self,sequence):
        return plan.sample((sequence-1)*.01,self.endpoint_dwell)

    @property
    def release_velocity_limit(self):return .02

    @property
    def release_max_current_drop(self):return 20

    @property
    def release_wire_duration(self):return .40+self.endpoint_dwell

    def target_position_upper(self):
        if self.moving_release and self.release is not None:return self.endpoint+.001+1e-6
        return super().target_position_upper()

    def configure_endpoint_dwell(self):
        require(self.duration==1.2 and self.integral_expected==0 and self.armed_at is None
                and self.endpoint_dwell==0. and not self.moving_release,'Endpoint dwell requires short unarmed KI=0 comparison')
        self.endpoint_dwell=.1

    def configure_velocity_comparison(self):
        require(not self.moving_release,'Moving release keeps original velocity bounds')
        super().configure_velocity_comparison()

    @property
    def release_count(self):
        return 45 if self.endpoint_dwell else 35

    def begin_release(self,definition,now,source):
        require(self.release is None and self.fc is not None and self.fd is None,'Repeated/nonactive release plan')
        require(self.task_definition is not None and self.task_seen_at is not None,'Release requires observed MOVE')
        fields={'start','endpoint','source','token'}
        if self.moving_release:fields|={'reference_ns','reference_position'}
        require(set(definition)==fields,'Unknown release plan fields')
        require(definition['source']==source and definition['token']==self.task_definition['token'],'Release owner/lease changed')
        require(definition['endpoint']==self.endpoint,'Release endpoint changed')
        start=definition['start']
        low,high=(.79,.82)if self.moving_release else(1.10+self.extra,1.16+self.extra)
        require(math.isfinite(start) and -.001<=start-now<=.02 and low<=start-self.task_at<=high,
                'Release outside fixed finite handover window')
        if self.moving_release:
            ns=definition['reference_ns'];q=definition['reference_position']
            require(type(ns)is int and any(v['ns']==ns and v['q']==q and v['current']==600 for v in self.target_history),
                    'Moving release lacks the exact independent wire reference')
            require(0<=now-ns*1e-9<=.005 and 0<=start-ns*1e-9<=.01,'Moving reference stale/future')
            first=plan.moving_position(definition,1);last=plan.moving_position(definition,35)
            require(q<=first<=q+.000097 and self.anchor<=first<last<=self.endpoint+.001,
                    'Moving release would jump or exceed6mrad target envelope')
        else:
            q=struct.unpack('<f',struct.pack('<f',self.endpoint))[0]
            require(self.last_target_q==q and self.last_target_ns is not None and 0<=now-self.last_target_ns*1e-9<.02,
                    'Release before the wire reached the fixed endpoint')
        require(self.fresh(now) and self.latest[3]['status']==1,'Release requires fresh active C feedback')
        self.release=dict(definition=deepcopy(definition),planned_at=now,last_sequence=0,last_source=None,
            first_source=None,last_current=600,wire_frames=0,first_low_ns=None,handover=None)
        if self.moving_release:self.release.update(source_targets=[],pending_wire=[],matched_sequences=[],moving_started=False)

    def accept_setpoint(self,msg,now,ros_now_ns):
        r=self.release;require(r is not None and self.fd is None,'Stream outside active release plan')
        d=r['definition'];seq=msg['sequence']
        require(msg['client_id']==d['source'] and msg['token']==d['token'],'Foreign release source/lease')
        require(msg['request_id']==0 and not msg['hold_until_lease_expiry'] and msg['valid_for']==.03,
                'Release must use a30ms nonheld stream')
        require(seq==r['last_sequence']+1 and 1<=seq<=self.release_count,'Repeated/missing/out-of-range release sequence')
        stamp=msg['header']['stamp'];age=(ros_now_ns-(stamp['sec']*10**9+stamp['nanosec']))*1e-9
        due=d['start']+(seq-1)*.01;published=now-age
        require(0<=age<=.02 and -.001<=published-due<=.01,'Release source late/stale or early')
        t=msg['target'];code=self.release_current(seq)
        require(t['mode']==4 and t['position']==self.release_position(seq) and t['velocity_limit']==self.release_velocity_limit
                and t['current_ratio']==plan.current_ratio(code) and all(t[k]==0 for k in('velocity','torque','kp','kd')),
                'Release target differs from fixed600-to1 plan')
        if r['first_source']is None:r['first_source']=published
        r['last_sequence']=seq;r['last_source']=published
        if self.moving_release:
            r['source_targets'].append(dict(sequence=seq,published=published,
                q=struct.unpack('<f',struct.pack('<f',t['position']))[0],current=code))
            self.join_moving_wire(now)

    def join_moving_wire(self,now):
        r=self.release
        if not self.moving_release or r is None:return
        pending=[]
        for wire in r['pending_wire']:
            matches=[s for s in r['source_targets']if s['q']==wire['q']and s['current']==wire['current']
                     and -.001<=wire['ns']*1e-9-s['published']<=.04]
            if not matches:
                require(now-wire['observed']<=.02,'Moving release wire lacks observed matching source20ms')
                pending.append(wire)
            else:
                require(len(matches)==1,'Ambiguous moving source/wire match')
                if matches[0]['sequence']not in r['matched_sequences']:r['matched_sequences'].append(matches[0]['sequence'])
        r['pending_wire']=pending

    def note_task_event(self,event,now):
        if event['state']==1:return
        r=self.release;require(r is not None,'Task ended before release handover')
        require(event['state']==3 and not event['result']['success'] and
                event['result']['message']=='Superseded by a newer manual target','Unexpected release task termination')
        require(r['definition']['start']-.001<=now<=r['definition']['start']+.04,'Task handover deadline40ms')
        if r['handover']is not None:require(r['handover']['event']==event,'Conflicting handover results')
        else:r['handover']=dict(at=now,event=deepcopy(event))

    def target_limits(self,q,v,current,ns,now):
        self.last_target_ns=ns
        self.target_history.append(dict(ns=ns,q=q,current=current))
        self.target_history=[x for x in self.target_history if ns-x['ns']<=80_000_000]
        r=self.release
        if r is None or ns*1e-9<r['definition']['start']:
            return super().target_limits(q,v,current,ns,now)
        if self.moving_release:
            first=struct.unpack('<f',struct.pack('<f',self.release_position(1)))[0]
            if not r['moving_started'] and q!=first:
                require(current==600 and v==round(self.release_velocity_limit*100) and r['definition']['reference_position']-1e-6<=q<=first+1e-6
                        and ns*1e-9<=r['definition']['start']+.02,'Moving handover discontinuity/deadline')
                return
            r['moving_started']=True
            require(v==round(self.release_velocity_limit*100) and 1<=current<=600 and self.anchor<=q<=self.target_position_upper(),
                    'Moving release wire envelope')
            require(any(q==struct.unpack('<f',struct.pack('<f',self.release_position(i)))[0]
                        and current==self.release_current(i) for i in range(1,self.release_count+1)),
                    'Moving release wire differs from the finite position/current plan')
            # Planned values alone are insufficient: each wire value must join
            # an independently observed live source, in either callback order.
            r['pending_wire'].append(dict(ns=ns,q=q,current=current,observed=now))
            self.join_moving_wire(now)
        else:
            expected=struct.unpack('<f',struct.pack('<f',r['definition']['endpoint']))[0]
            require(q==expected and v==2 and 1<=current<=600,'Release wire position/velocity/current boundary')
        if self.endpoint_dwell and ns*1e-9<r['definition']['start']+self.endpoint_dwell:
            require(current==600,'Current decreased during fixed endpoint dwell')
        if not r['wire_frames']:require(current==600,'Release handover must retain600 current code')
        require(0<=r['last_current']-current<=self.release_max_current_drop,'Release wire current resumed or fell too abruptly')
        require(ns*1e-9<=r['definition']['start']+self.release_wire_duration,'Release ordinary target after finite deadline')
        if current==1 and r['first_low_ns']is None:r['first_low_ns']=ns
        r['last_current']=current;r['wire_frames']+=1

    def valid_expiry_reason(self,state):
        if state['error']!='Setpoint validity expired':return super().valid_expiry_reason(state)
        # The explicit MotorSetpoint TTL uses a different Runtime reason from
        # activation/publisher expiry. Accept it only after this observed stream
        # and its actual FD in the expected25..50ms expiry window.
        r=self.release
        return (r is not None and r['last_source']is not None and self.fd is not None
                and .025<=self.fd*1e-9-r['last_source']<=.05)

    def activation_deadlines(self,now):
        self.join_moving_wire(now)
        r=self.release
        if r is None:return super().activation_deadlines(now)
        if self.coff is None:require(now-self.armed_at<=1.75+self.extra,'Finite release total activation deadline')
        if self.fd is None:
            start=r['definition']['start'];require(now-start<=self.release_wire_duration,'Release FD deadline')
            require(r['first_source']is not None or now-start<=.02,'Release stream not independently observed20ms')
            require(r['handover']is not None or now-start<=.04,'Release task handover missing40ms')
            if r['last_source']is not None:require(now-r['last_source']<=.05,'Release stream expiry FD deadline50ms')

    def completed_release(self,source_loss=False):
        r=self.release;require(r is not None and self.fd is not None and self.coff is not None,'Release closure incomplete')
        require(r['handover']is not None and r['last_source']is not None and r['wire_frames']>0,'Release handover/source/wire proof missing')
        require(.025<=(self.fd*1e-9-r['last_source'])<=.05,'Release source expiry outside25..50ms')
        if self.moving_release:
            require(not r['pending_wire'] and sorted(r['matched_sequences'])==list(range(1,r['last_sequence']+1)),
                    'Moving release lacks the observed source/wire positions')
        if not source_loss:
            require(r['last_sequence']==self.release_count and r['last_current']==1 and r['first_low_ns']is not None,
                    'Release did not reach final nonzero current')
            require((self.fd-r['first_low_ns'])*1e-9>=.05,'Final nonzero current hold below50ms')
        return deepcopy(r)

    def summary(self):
        return dict(super().summary(),release=deepcopy(self.release),endpoint_dwell=self.endpoint_dwell,moving_release=self.moving_release)
