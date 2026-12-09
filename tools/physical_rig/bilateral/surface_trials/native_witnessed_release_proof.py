"""Separately selected12mrad quintic and A/C witnessed rapid withdrawal."""
from copy import deepcopy
import math

from native_ac_damped_release_proof import JointProof
from native_mode4_move_proof import require
from native_motion_feedback import MotionFeedback
import native_mode4_motion_release_plan as plan


class WitnessedJointProof(JointProof):
    def __init__(self,source):
        super().__init__(source,3,False)
        self.duration=plan.MOVE_DURATION
        self.moving_release=True
        self.motion=MotionFeedback()
        self.motion_since=0.
        self.task_wire_started=False
        self.task_motion_start_ns=None
        self.motion_bootstrap_resets=[]
        self.motion_bootstrap_deferred=0
        self.first_low_motion=None

    def configure_moving_release(self):raise RuntimeError('Witnessed profile cannot select old moving release')
    def task_contract(self):
        return dict(distance=plan.MOVE_DISTANCE,max_velocity=plan.TASK_MAX_VELOCITY,
                    max_acceleration=plan.TASK_MAX_ACCELERATION,velocity_limit=.04)

    @property
    def release_count(self):return plan.RELEASE_SAMPLES
    @property
    def release_velocity_limit(self):return .04
    @property
    def release_max_current_drop(self):return 599
    @property
    def release_wire_duration(self):return .10

    def target_position_upper(self):
        return self.endpoint+1e-6 if self.endpoint is not None else self.anchor+2*plan.BIN

    def check_move_target(self,q,v,current,ns,now):
        require(current==600,'Witnessed MOVE initial current changed')
        if v==2 and not self.task_wire_started:
            require((self.task_at is None or ns*1e-9<=self.task_at+.025)
                    and abs(q-self.anchor)<=2*plan.BIN,'Old activation target persisted into MOVE')
            return
        require(v==4 and self.task_at is not None,'Witnessed MOVE requires velocity code4 after task')
        if not self.task_wire_started:self.task_motion_start_ns=ns
        self.task_wire_started=True

    def arm(self,now,anchor):
        require(self.native_ready(now,disabled=True),'ARM requires fresh raw-matched native A/C feedback')
        super().arm(now,anchor)

    def native_ready(self,now,disabled=False):
        return all(rows and 0<=now-rows[-1]['receive_time']<.020
                   and(not disabled or(rows[-1]['_status']==0 and not rows[-1]['target_active']))
                   for rows in self.motion.history.values())

    def begin_maintenance(self,now,mode):
        super().begin_maintenance(now,mode);self.motion=MotionFeedback();self.motion_since=now

    def end_maintenance(self,now):
        super().end_maintenance(now);self.motion=MotionFeedback();self.motion_since=now

    def motion_observe(self,method,*args):
        now=args[-1]
        if self.armed_at is None and not self.fresh_off(now):
            # Initial raw discovery/draining must finish before metadata can
            # create a join prefix. ARM still requires both fresh joined streams.
            self.motion_bootstrap_deferred+=1
            return
        try:getattr(self.motion,method)(*args)
        except ValueError as error:
            # DDS readers can discover reliable metadata before best-effort raw
            # feedback. A disabled pre-ARM bootstrap may discard that incomplete
            # prefix; no active epoch or motion witness can use such a reset.
            allowed=('Native feedback missing matching raw frame20ms','Native motion feedback counter gap')
            if(str(error)not in allowed or self.armed_at is not None or not self.fresh_off(now)
               or len(self.motion_bootstrap_resets)>=4):raise
            old=self.motion;self.motion_bootstrap_resets.append(dict(at=now,reason=str(error),
                last_counts=dict(old.last_count),pending_counts={a:sorted(v)for a,v in old.pending.items()}))
            self.motion=MotionFeedback()
            self.motion.raw={a:{ns:b for ns,b in values.items()if 0<=now-ns*1e-9<=.020}
                             for a,values in old.raw.items()}
            self.motion.coordinate_offsets=dict(old.coordinate_offsets)
            getattr(self.motion,method)(*args)

    def frame(self,kind,can_id,data,ns,now):
        super().frame(kind,can_id,data,ns,now)
        b=bytes(data)
        if(kind=='RX'and can_id==0 and b[0]&15 in(1,3)
           and not(b[0]in(1,3)and b[1]==0 and b[2]in(51,85))
           and self.maintenance is None and ns*1e-9>=self.motion_since and self.fd is None and self.failure is None
           and(self.armed_at is not None or 0<=now-ns*1e-9<=.020)):
            self.motion_observe('observe_raw',b[0]&15,ns,b,now)
        self.confirm_first_low_motion(now)

    def observe_native_feedback(self,axis,value,now):
        if(self.maintenance is None and value['receive_time']>=self.motion_since and self.fd is None and self.failure is None
           and(self.armed_at is not None or 0<=now-value['receive_time']<=.020)):
            self.motion_observe('observe_feedback',axis,value,now)
        self.confirm_first_low_motion(now)

    def confirm_first_low_motion(self,now):
        """Validate the actual first low wire event after both input streams join.

        Selection is earlier than current withdrawal. A later stall must not
        inherit the earlier witness. Waiting here only joins observations;
        it neither extends a command TTL nor delays a stop.
        """
        if self.failure is not None or self.first_low_motion is not None or self.release is None:return
        ns=self.release['first_low_ns']
        if ns is None:return
        end=ns*1e-9
        require(now-end<=.020,'First low wire motion evidence missing20ms')
        # Seeing a joined frame on/after the event establishes that all earlier
        # consecutive native counters have arrived, regardless of callback order.
        if not all(last is not None and last>=ns for last in self.motion.last_ns.values()):return
        event=plan.witness(self.motion.snapshot(end-.1),end,self.task_motion_start_ns*1e-9)
        self.first_low_motion=event
        require(event['passed'],'A/C motion ceased before first low wire')

    def completed_release(self,source_loss=False):
        result=super().completed_release(source_loss)
        require(self.first_low_motion is not None and self.first_low_motion['passed'],
                'Release lacks actual first low wire motion proof')
        return result

    def reference_velocity(self,ns):
        last=next((v for v in self.target_history if v['ns']==ns and v['current']==600),None)
        require(last is not None,'Witnessed handover reference not observed')
        prior=[v for v in self.target_history if 10_000_000<=ns-v['ns']<=20_000_000 and v['current']==600]
        require(prior,'Witnessed handover lacks preceding wire positions')
        first=max(prior,key=lambda v:v['ns']);speed=(last['q']-first['q'])/((ns-first['ns'])*1e-9)
        require(.020<=speed<=.040,'Witnessed source position velocity outside expected motion band')
        return min(.030,max(.026,speed))

    def propose_release(self,now,source,token):
        if self.task_motion_start_ns is None:return None
        origin=self.task_motion_start_ns*1e-9
        if not plan.EARLIEST_WITNESS<=now-origin<=plan.LATEST_WITNESS:return None
        if not all(self.motion.history.values()):return None
        # Leave processing/independent ACK time inside the original5ms wire
        # reference bound; wait for the next observed target if this one is old.
        if self.last_target_ns is None or not 0<=now-self.last_target_ns*1e-9<=.0015:return None
        end=max(v[-1]['receive_time'] for v in self.motion.history.values())+1e-9
        if not 0<=now-end<=.004:return None
        history=self.motion.snapshot(end-.1)
        try:motion=plan.witness(history,end,origin)
        except ValueError:return None
        if not motion['passed']:return None
        velocity=self.reference_velocity(self.last_target_ns)
        return dict(start=now+.005,endpoint=self.endpoint,source=source,token=token,
                    reference_ns=self.last_target_ns,reference_position=self.last_target_q,
                    reference_velocity=velocity,motion=motion,motion_selected_at=now)

    def release_position(self,sequence):
        d=self.release['definition'];first=d['reference_position']+d['reference_velocity']*(d['start']-d['reference_ns']*1e-9+.006)
        return plan.release_samples(self.anchor,first,d['reference_velocity'])[sequence-1]['position']

    def release_current(self,sequence):
        require(type(sequence)is int and 1<=sequence<=6,'Invalid witnessed source sequence')
        return 600 if sequence==1 else 1

    def release_inputs_ready(self,definition,now):
        selected=definition['motion_selected_at']
        require(math.isfinite(selected) and math.isfinite(now) and 0<=now-selected<=.004,
                'Independent witnessed input wait exceeds4ms')
        for axis in(1,3):
            last=definition['motion']['axes'][str(axis)]['0.02']['last']
            require(math.isfinite(last) and last<definition['motion']['end'],
                    'Invalid selected native acquisition time')
            rows=self.motion.history[axis]
            if not rows or rows[-1]['receive_time']<last:return False
        return True

    def begin_release(self,definition,now,source):
        require(self.release is None and self.fc is not None and self.fd is None,'Repeated/nonactive witnessed release')
        require(self.task_definition is not None and self.task_seen_at is not None and self.task_wire_started,'Witnessed release lacks actual MOVE')
        require(set(definition)=={'start','endpoint','source','token','reference_ns','reference_position','reference_velocity','motion','motion_selected_at'},'Witnessed release fields differ')
        d=definition;selected=d['motion_selected_at'];start=d['start']
        require(all(math.isfinite(v) for v in (selected,start)) and 0<=now-selected<=.004 and start==selected+.005,
                'Independent witnessed handover exceeds4ms')
        require(d['source']==source and d['token']==self.task_definition['token'] and d['endpoint']==self.endpoint,'Witnessed source/lease/endpoint differs')
        require(0<=selected-d['motion']['end']<=.004,'Selected motion evidence is stale/future')
        own=plan.witness(self.motion.snapshot(d['motion']['end']-.1),d['motion']['end'],self.task_motion_start_ns*1e-9)
        require(own['passed'] and own==d['motion'],'Independent A/C raw motion differs')
        ns=d['reference_ns'];q=d['reference_position']
        require(type(ns)is int and any(v['ns']==ns and v['q']==q and v['current']==600 for v in self.target_history),'Witnessed source reference differs')
        require(0<=now-ns*1e-9<=.005 and 0<=start-ns*1e-9<=.01,'Witnessed wire reference stale/future')
        require(d['reference_velocity']==self.reference_velocity(ns),'Witnessed reference velocity differs')
        first=q+d['reference_velocity']*(start-ns*1e-9+.006)
        require(q<=first<=q+.00049,'Witnessed first position projection exceeds0.49mrad')
        values=plan.release_samples(self.anchor,first,d['reference_velocity'])
        require(values[-1]['position']<=self.endpoint+1e-6 and self.fresh(now) and self.latest[3]['status']==1,'Witnessed release envelope/freshness')
        self.release=dict(definition=deepcopy(d),planned_at=now,last_sequence=0,last_source=None,first_source=None,
                          last_current=600,wire_frames=0,first_low_ns=None,handover=None,
                          source_targets=[],pending_wire=[],matched_sequences=[],moving_started=False)

    def activation_deadlines(self,now):
        super().activation_deadlines(now)
        self.confirm_first_low_motion(now)
        if self.failure is None and self.armed_at is not None and self.fd is None:
            self.motion.tick(now)
            require(self.native_ready(now),'Native A/C motion feedback missing/stale20ms')
            if self.task_at is not None and self.release is None:
                require(now-self.task_at<=plan.LATEST_WITNESS+.01,'No A/C motion witness in finite opportunity')

    def summary(self):
        return dict(super().summary(),witnessed_release=True,native_motion_counts=self.motion.last_count,
                    task_motion_start_ns=self.task_motion_start_ns,
                    motion_bootstrap_resets=self.motion_bootstrap_resets,
                    motion_bootstrap_deferred=self.motion_bootstrap_deferred,
                    first_low_motion=deepcopy(self.first_low_motion),
                    native_motion_offsets=self.motion.coordinate_offsets,physical_moving_release_qualified=False)
