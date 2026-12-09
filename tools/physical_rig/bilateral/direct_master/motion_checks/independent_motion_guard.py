"""Independent state/feedback/native-command checks. No transport or actuation.

Uses the selected monitor's 100ms observation freshness and original physical
limits. The controller's 20ms input / 40ms stop limits remain separate. This
component does not establish process identity, register readback or admission.
"""
import math
from collections import deque
import geometry_positive
import geometry_negative
import geometry_unloaded
from catchup_motion_limit_axis_gain_contract import derive, require_wire
from selected_native_codec import decode_mit, native_estimate, latest_at_or_before

IDENTITY = ('motor_id','master_id','mode','simulated','direction','software_offset','pmax','vmax','tmax')
STATE_FIELDS = IDENTITY + ('phase','status','ready','feedback_fresh','absolute_position_valid',
    'feedback_receive_time','feedback_count','host_fault','device_fault','active_source','control_owner',
    'target_active','task_active','mos_temperature','rotor_temperature','position','native_position',
    'velocity','torque','output_inhibited')
FEEDBACK_FIELDS = ('motor_id','feedback_count','receive_time','position','native_position','absolute_position',
    'absolute_position_valid','velocity','torque','target_active','applied_target_sequence','mos_temperature','rotor_temperature')
GEOMETRIES = {'contact-negative':geometry_negative, 'contact-positive':geometry_positive,
              'loaded-positive':geometry_positive, 'unloaded':geometry_unloaded}
AGE = .1

def finite(x):return type(x) in (float,int) and math.isfinite(x)
def fresh(stamp, now, limit=AGE):return finite(stamp) and finite(now) and 0 <= now-stamp < limit

class IndependentMotionGuard:
    def __init__(self, *, epoch, source, parameters, mode, states, feedback, observed_at, simulated):
        if type(epoch) is not int or not 0 < epoch < 2**64 or type(source) is not str or not source:
            raise ValueError('Bound epoch and controller source required')
        if mode not in GEOMETRIES or type(simulated) is not bool:
            raise ValueError('Explicit geometry and device scope required')
        if mode != 'unloaded' and parameters['coupling_damping'] != .35:
            raise ValueError('Contact coupling damping must be0.35')
        if set(states)!={1,2,3} or set(feedback)!={1,2,3}:
            raise ValueError('All three initial axes required')
        self.epoch,self.source,self.mode,self.simulated=epoch,source,mode,simulated
        self.geometry=GEOMETRIES[mode];self.envelopes=derive(parameters)
        self.origins={a:states[a]['position'] for a in (1,2,3)}
        self.geometry_entry=self.geometry.physical_entry(self.origins)
        self.identities={a:{k:states[a][k] for k in IDENTITY} for a in (1,2,3)}
        self.failure=None;self.last_now=observed_at;self.armed_at=observed_at;self.active_at=None;self.stop_at=None
        self.states={};self.feedbacks={};self.seen={};self.previous={};self.sequences={}
        self.wire={a:deque(maxlen=256) for a in (1,2)};self.tx_stamp={}
        self.peaks={a:dict(speed=0.,travel=0.,reported_torque=0.,native_estimate=0.) for a in (1,2,3)}
        self.checked={a:0 for a in (1,2,3)};self.native_checked={1:0,2:0}
        for a in (1,2,3):
            row=states[a];ident=self.identities[a]
            if (ident!=dict(motor_id=a,master_id=0,mode=1,simulated=simulated,direction=1.,software_offset=0.,pmax=12.5,vmax=50.,tmax=10.)
                    or row['phase']!=0 or row['status']!=0 or row['target_active'] or row['active_source']
                    or not row['absolute_position_valid'] or not fresh(row['feedback_receive_time'],observed_at,.02)
                    or not fresh(feedback[a]['receive_time'],observed_at,.02)):
                raise ValueError('Fresh disabled unmodified initial identity required')
            self.state(a,row,observed_at)
            self.feedback(a,feedback[a],observed_at)
        if self.failure:raise ValueError('Initial motion guard: '+self.failure['reason'])

    def fail(self, reason, now, **detail):
        if self.failure is None:self.failure=dict(reason=reason,at=now,**detail)
        return False

    def clock(self, now):
        if self.failure:return False
        if not finite(now) or now<self.last_now:return self.fail('Invalid observation clock',now)
        self.last_now=now;return True

    def stop(self, now):
        if self.stop_at is None:self.stop_at=now

    def state(self, axis, row, now):
        if not self.clock(now):return False
        try:
            if axis not in (1,2,3) or any(row[k]!=self.identities[axis][k] for k in IDENTITY):
                return self.fail('Axis identity changed',now,axis=axis)
            self.states[axis]=dict(row);self.seen['state',axis]=now
            if self.stop_at is None and (row['device_fault'] or row['host_fault'] or not row['ready']):
                return self.fail('Axis fault or not ready',now,axis=axis)
            if (row['control_owner'] or row['task_active'] or row['active_source'] not in ('',self.source)
                    or axis==3 and (row['active_source'] or row['target_active'] or self.stop_at is None and (row['phase']!=0 or row['status']!=0))):
                return self.fail('Unexpected owner, task or source',now,axis=axis)
            if not all(finite(row[k]) for k in ('feedback_receive_time','mos_temperature','rotor_temperature')):
                return self.fail('Invalid axis state values',now,axis=axis)
            if max(row['mos_temperature'],row['rotor_temperature']) >= (48 if axis==3 else 50):
                return self.fail('Temperature boundary',now,axis=axis)
            if self.stop_at is not None:return True
            if axis in (1,2):
                if row['phase'] not in (0,1,2) or row['status'] not in (0,1):
                    return self.fail('Unexpected AB phase/status',now,axis=axis)
                if self.active_at is not None and (row['phase']!=2 or row['status']!=1 or row['active_source']!=self.source):
                    return self.fail('AB active state/source lost',now,axis=axis)
            return True
        except (KeyError,TypeError,ValueError) as e:return self.fail('Incomplete axis state: '+str(e),now,axis=axis)

    def feedback(self, axis, row, now, matched_off=False, post_stop_request=False):
        if not self.clock(now):return False
        try:
            if axis not in (1,2,3) or row['motor_id']!=axis or type(row['feedback_count']) is not int or row['feedback_count']<0:
                return self.fail('Invalid feedback axis/count',now,axis=axis)
            if not all(finite(row[k]) for k in ('receive_time','position','native_position','absolute_position','velocity','torque','mos_temperature','rotor_temperature')):
                return self.fail('Nonfinite feedback',now,axis=axis)
            if not fresh(row['receive_time'],now):return self.fail('Stale/future feedback',now,axis=axis)
            if self.stop_at is not None and post_stop_request and not row['absolute_position_valid']:
                # The separate original off proof owns post-latch raw/typed evidence.
                return True
            if not row['absolute_position_valid']:return self.fail('Invalid absolute coordinate',now,axis=axis)
            previous=self.previous.get(axis)
            if previous is not None and self.stop_at is None and not fresh(previous[1],now):
                return self.fail('Previous feedback expired before next receipt',now,axis=axis)
            if previous is not None and (row['feedback_count']!=previous[0]+1 or row['receive_time']<previous[1]):
                return self.fail('Feedback count gap/regression',now,axis=axis)
            self.previous[axis]=(row['feedback_count'],row['receive_time'])
            self.feedbacks[axis]=dict(row);self.seen['feedback',axis]=now;self.checked[axis]+=1
            self.geometry.physical_sample(axis,row['position'],self.origins[axis],row['velocity'])
            values=dict(speed=abs(row['velocity']),travel=abs(row['position']-self.origins[axis]),reported_torque=abs(row['torque']))
            for name,value in values.items():
                self.peaks[axis][name]=max(self.peaks[axis][name],value)
                if value > dict(speed=.5,travel=.4,reported_torque=.8)[name]:return self.fail(name+' boundary',now,axis=axis,value=value)
            if max(row['mos_temperature'],row['rotor_temperature']) >= (48 if axis==3 else 50):return self.fail('Temperature boundary',now,axis=axis)
            if row['target_active']:
                sequence=row['applied_target_sequence']
                if type(sequence) is not int or sequence<=0 or sequence<self.sequences.get(axis,0):return self.fail('Invalid/regressed applied sequence',now,axis=axis)
                self.sequences[axis]=sequence
            elif self.active_at is not None and self.stop_at is None and axis in (1,2):
                return self.fail('AB active target lost',now,axis=axis)
            if axis in (1,2):
                stamp,actual=latest_at_or_before(self.wire[axis],row['receive_time'])
                if actual is not None and not matched_off:
                    estimate=native_estimate(actual,row,self.identities[axis]);self.native_checked[axis]+=1
                    if not finite(estimate) or abs(estimate)>.8:return self.fail('Decoded P/D/FF effort boundary',now,axis=axis,estimate=estimate)
                    self.peaks[axis]['native_estimate']=max(self.peaks[axis]['native_estimate'],abs(estimate))
                if self.active_at is not None and self.stop_at is None and (actual is None or stamp<self.armed_at or not fresh(stamp,row['receive_time'])):
                    return self.fail('Missing/future/stale native tuple during ACTIVE',now,axis=axis)
            return True
        except (KeyError,TypeError,ValueError) as e:return self.fail('Feedback geometry/format: '+str(e),now,axis=axis)

    def tx(self, frame, now, matched_off=False):
        if not self.clock(now):return False
        try:
            axis=frame['can_id']
            if axis not in (1,2):return True # PassiveC and broker own other identifiers.
            stamp=frame['received_steady']*1e-9
            if stamp<self.armed_at:return True
            if not fresh(stamp,now) or frame['length']!=8 or frame['channel']!=0 or any(frame[k] for k in ('fd','brs','error','extended','rtr')):
                return self.fail('Malformed/stale AB TX',now,axis=axis)
            if stamp<self.tx_stamp.get(axis,0):return self.fail('AB TX timestamp regression',now,axis=axis)
            self.tx_stamp[axis]=stamp;data=list(frame['data'])
            if data[:7]==[255]*7 and data[7] in (252,253,254):
                if data[7]==254 or data[7]==252 and self.stop_at is not None:return self.fail('Unexpected ENABLE/ZERO command',now,axis=axis)
                return True
            if matched_off:return self.fail('MIT after matched disabled acquisition',now,axis=axis)
            require_wire(frame,self.envelopes)
            self.wire[axis].append((stamp,decode_mit(data,self.identities[axis])))
            return True
        except (KeyError,TypeError,ValueError,IndexError) as e:return self.fail('AB wire contract: '+str(e),now)

    def activate(self, now):
        if self.active_at is not None:return True
        if self.failure or self.stop_at is not None:return False
        for a in (1,2):
            s=self.states[a];f=self.feedbacks[a]
            stamp,actual=latest_at_or_before(self.wire[a],f['receive_time'])
            if (s['phase']!=2 or s['status']!=1 or s['active_source']!=self.source or not f['target_active']
                    or actual is None or not fresh(stamp,f['receive_time'])):return False
        self.active_at=now;return True

    def tick(self, now, epoch):
        if not self.clock(now):return False
        if type(epoch) is not int or epoch!=self.epoch:return self.fail('Bus epoch changed',now)
        if self.stop_at is not None:return True
        for a in (1,2,3):
            if not fresh(self.seen['state',a],now) or not fresh(self.feedbacks[a]['receive_time'],now):
                return self.fail('Missing/future/stale live axis observation',now,axis=a)
        return True

    def report(self):
        return dict(mode=self.mode,epoch=self.epoch,source=self.source,simulated=self.simulated,origins=self.origins,
            geometry_entry=self.geometry_entry,identities=self.identities,envelopes=self.envelopes,
            armed_at=self.armed_at,active_at=self.active_at,stop_at=self.stop_at,failure=self.failure,
            checked=self.checked,native_checked=self.native_checked,peaks=self.peaks,
            feedback_observer_limit_s=AGE,hardware_admission=False,
            scope='Independent host observation, geometry and native effort estimate; not exact device application or physical admission.')
