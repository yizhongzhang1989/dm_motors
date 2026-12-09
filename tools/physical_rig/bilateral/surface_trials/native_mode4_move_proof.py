"""Pure proof for one C activation and a bounded5mrad finite MOVE."""
import math
import struct
from copy import deepcopy

FD=bytes([255]*7+[253])
FC=bytes([255]*7+[252])
POSITION_BIN=25/65535


def require(value,message):
    if not value:
        raise RuntimeError(message)


class MoveProof:
    def __init__(self,duration=1.2):
        require(duration in(1.2,3.2),'Unsupported finite MOVE duration')
        self.duration=duration;self.extra=2. if duration==3.2 else 0.
        self.latest={};self.origins={};self.last_ns={};self.failure=None
        self.armed_at=None;self.anchor=None;self.first_target=None
        self.fc=None;self.fd=None;self.coff=None;self.enable_count=0
        self.targets_before=0;self.targets_after=0;self.mode_writes=[]
        self.off_since=None;self.maxima={i:dict(velocity=0.,torque=0.,travel=0.)for i in(1,2,3)}
        self.watching=False;self.seen_enabled=False
        self.tail_after_ns=None;self.tail_first={}
        self.task_id=None;self.task_at=None;self.task_definition=None;self.endpoint=None;self.last_target_q=None;self.task_seen_at=None
        self.maintenance=None;self.maintenance_history=[]
        self.integral_expected=None;self.integral_queries=[];self.integral_replies=[]
        self.velocity_limits={1:.1,2:.1,3:.1}

    def configure_velocity_comparison(self):
        require(self.duration==1.2 and self.integral_expected==0 and self.armed_at is None
                and self.velocity_limits=={1:.1,2:.1,3:.1},'Velocity comparison requires short unarmed KI=0 profile')
        self.velocity_limits={1:.2,2:.1,3:.2}

    def configure_integral_comparison(self):
        require(self.duration==1.2 and self.armed_at is None,'Integral comparison requires short unarmed profile')
        self.integral_expected=0

    def verify_integral(self,now):
        if self.integral_expected is None:return
        modes=[v['ns']for v in self.mode_writes if v['mode']==4]
        require(modes,'Integral verification lacks mode4 preparation')
        start=max(modes)
        queries=[ns for ns in self.integral_queries if ns>start]
        replies=[v for v in self.integral_replies if v['ns']>start]
        require(len(queries)==len(replies)==1,'Integral verification needs one raw query/reply')
        q,r=queries[0],replies[0]
        require(q<r['ns'] and r['ns']-q<50_000_000 and 0<=now-r['ns']*1e-9<.5
                and r['raw']==self.integral_expected,'Integral raw readback differs or is stale')

    def begin_maintenance(self,now,mode):
        require(self.maintenance is None and mode in(1,4),'Invalid/repeated maintenance phase')
        require(self.fresh_off(now)and(self.armed_at is None or self.coff is not None),
                'Maintenance requires disabled feedback outside an active epoch')
        self.maintenance=dict(mode=mode,start=now,deadline=now+.5,write_ns=None,readback_ns=None,strict_since=None)
        if self.tail_after_ns is not None:self.tail_first={}

    def maintenance_allows_age(self,axis,now):
        return (axis==3 and self.maintenance is not None and now<=self.maintenance['deadline']
                and(self.armed_at is None or self.coff is not None)
                and len(self.latest)==3 and all(v['status']==0 for v in self.latest.values()))

    def maintenance_strict(self,now,ready):
        if self.maintenance is None:return
        if ready:
            if self.maintenance['strict_since']is None:self.maintenance['strict_since']=now
        else:self.maintenance['strict_since']=None

    def maintenance_settled(self,now):
        x=self.maintenance
        return (x is not None and now<=x['deadline']and x['write_ns']is not None and x['readback_ns']is not None
                and x['readback_ns']>x['write_ns']
                and self.fresh_off(now)and self.latest[3]['ns']>x['readback_ns']
                and x['strict_since']is not None and now-x['strict_since']>=.05)

    def end_maintenance(self,now):
        require(self.maintenance_settled(now),'Maintenance lacks confirmed mode and50ms strict feedback')
        self.maintenance_history.append(dict(self.maintenance,end=now));self.maintenance=None
        if self.tail_after_ns is not None:self.tail_after_ns=int(now*1e9);self.tail_first={}

    def abort_maintenance(self,now):
        require(self.failure is not None,'Maintenance abort requires a recorded failure')
        if self.maintenance is not None:
            self.maintenance_history.append(dict(self.maintenance,end=now,aborted=True));self.maintenance=None
        if self.tail_after_ns is not None:self.tail_after_ns=int(now*1e9);self.tail_first={}

    def fail(self,message):
        if self.failure is None:self.failure=str(message)

    def arm(self,now,anchor):
        require(self.maintenance is None,'ARM forbidden during disabled maintenance')
        require(self.armed_at is None,'Repeated ARM')
        require(self.fresh_off(now),'ARM requires fresh independent ABC disabled feedback')
        self.verify_integral(now)
        require(math.isfinite(anchor),'Nonfinite activation anchor')
        self.armed_at=now;self.anchor=anchor
        self.origins={i:v['pc']for i,v in self.latest.items()}

    def fresh(self,now):
        return len(self.latest)==3 and all(0<=now-v['ns']*1e-9<.020 for v in self.latest.values())

    def fresh_off(self,now):
        return self.fresh(now) and all(v['status']==0 for v in self.latest.values())

    def begin_tail(self,now):
        require(self.tail_after_ns is None,'Tail already started')
        self.tail_after_ns=int(now*1e9);self.tail_first={}

    def tail_span(self,now):
        if not self.fresh_off(now)or len(self.tail_first)!=3:return 0.
        return min((self.latest[a]['ns']-self.tail_first[a])*1e-9 for a in(1,2,3))

    def check_state_flags(self,axis,state,now):
        require(not state['host_fault']and not state['device_fault'],'State reports host/device fault')
        if not state['output_inhibited']:return
        # Runtime::fault() also implements command-expiry withdrawal: inhibit,
        # selected-mode FD, then fresh disabled feedback. It is not a latched
        # host/device fault. Accept only this observed, bounded transaction.
        require(axis==3 and state['mode']==4 and self.valid_expiry_reason(state)
                and not state['target_active']and not state['task_active']
                and self.fc is not None and self.fd is not None
                and 0<=now-self.fd*1e-9<=.05
                and((state['phase']==3 and state['status']in(0,1))
                    or(state['phase']==0 and state['status']==0 and self.coff is not None)),
                'Output inhibition outside observed command-expiry withdrawal')

    def valid_expiry_reason(self,state):
        return state['error']=='command publisher timeout'

    def target_position_upper(self):
        return self.endpoint+1e-6 if self.endpoint is not None else self.anchor+2*POSITION_BIN

    def task_contract(self):
        return dict(distance=.005,max_velocity=.01,max_acceleration=.05,velocity_limit=.02)

    def accept_task(self,request,now,source):
        require(self.fc is not None and self.fd is None,'Task requires a live confirmed activation')
        require(request['client_id']==source and request['token']and request['kind']==7,'Foreign/unleased task')
        task=request['task'];target=task['target'];contract=self.task_contract()
        require(task['kind']==1 and task['duration']==self.duration and task['max_velocity']==contract['max_velocity']
                and task['max_acceleration']==contract['max_acceleration'] and task['tolerance']==.0008 and task['settling_time']==.1,
                'Task trajectory contract changed')
        require(task['amplitude']==task['frequency']==task['ramp_time']==0 and not task['times']and not task['positions'],
                'Unexpected task waveform')
        require(target['mode']==4 and target['velocity_limit']==contract['velocity_limit'] and target['current_ratio']==.06
                and all(target[k]==0 for k in('velocity','torque','kp','kd')),'Task target fields changed')
        endpoint=target['position'];require(math.isfinite(endpoint)and abs(endpoint-(self.anchor+contract['distance']))<=2*POSITION_BIN,
                'Task endpoint differs from declared finite displacement')
        if self.task_id is not None:
            require(request['request_id']==self.task_id and request==self.task_definition,'Multiple/changed MOVE requests')
            return
        require(now-self.fc*1e-9<=.1,'MOVE request missed activation deadline')
        self.task_id=request['request_id'];self.task_at=now;self.task_definition=request;self.endpoint=endpoint

    def target_position_lower(self):return self.anchor-2*POSITION_BIN

    def target_limits(self,q,v,current,ns,now):
        self.check_move_target(q,v,current,ns,now)

    def check_move_target(self,q,v,current,ns,now):
        require((v,current)==(2,600),'Activation velocity/current codes changed')

    def enabled_allowed(self,axis):
        return axis==3 and self.armed_at is not None

    def frame(self,kind,can_id,data,ns,now):
        data=bytes(data)
        require(len(data)==8 and ns>0,'Malformed CAN frame')
        if kind=='TX':
            if can_id in {i+256*j for i in(1,2,3)for j in range(4)} and data==FD:
                if self.fc is not None and can_id==0x303 and self.fd is None:self.fd=ns
                return
            if can_id==0x303:
                require(self.maintenance is None,'Ordinary target/ENABLE forbidden during disabled maintenance')
                require(self.armed_at is not None and ns*1e-9>=self.armed_at,'C command before ARM')
                require(self.fd is None,'C output resumed after FD')
                if data==FC:
                    require(self.fc is None and self.first_target is not None,'FC requires unique preceding bounded target')
                    self.fc=ns;self.enable_count+=1
                    return
                q,v,current=struct.unpack('<fHH',data)
                require(math.isfinite(q),'Nonfinite mode4 position')
                self.target_limits(q,v,current,ns,now)
                if self.fc is None:
                    require(abs(q-self.anchor)<=2*POSITION_BIN,'Activation absolute position changed')
                    if self.first_target is None:self.first_target=data.hex()
                    require(data.hex()==self.first_target,'Activation target changed beforeFC')
                    self.targets_before+=1
                else:
                    upper=self.target_position_upper()
                    require(self.target_position_lower()<=q<=upper,'MOVE target left fixed position envelope')
                    if self.task_at is not None and now-self.task_at>.025 and self.last_target_q is not None:
                        require(q>=self.last_target_q-1e-6,'Unexpected MOVE target reversal')
                    self.last_target_q=q;self.targets_after+=1
                return
            require(can_id==2047 and data[0]in(1,2,3)and data[1]==0,'Unexpected control route')
            if data[2]==204:require(data[3:]==bytes(5),'Malformed query');return
            if data[2]==51:
                if data[3]==26:
                    require(self.integral_expected is not None and data[0]==3 and data[4:]==bytes(4)
                        and self.fresh_off(now) and(self.armed_at is None or self.coff is not None),
                        'Integral read outside configured disabled preparation')
                    self.integral_queries.append(ns);return
                require(data[3]in(7,9,10,16,20,21,22,23,32,80,81)and data[4:]==bytes(4),'Unexpected register read')
                return
            require(data[:4]==bytes([3,0,85,10]),'Forbidden RAM/zero/Flash write')
            mode=struct.unpack('<I',data[4:])[0]
            require(mode in(1,4)and self.fresh_off(now),'Mode change outside fresh disabled state')
            require((mode==4 and self.armed_at is None)or(mode==1 and(self.fc is None or self.coff is not None)),
                    'Mode change during activation')
            if self.failure is None:
                x=self.maintenance
                require(x is not None and x['mode']==mode and x['write_ns']is None and now<=x['deadline'],
                        'Mode write outside the acknowledged maintenance phase')
                x['write_ns']=ns
            self.mode_writes.append(dict(mode=mode,ns=ns))
            return
        require(kind=='RX'and can_id==0,'Unexpected CAN receive route')
        axis=data[0]&15
        require(axis in(1,2,3),'Unexpected motor ID')
        if data[0]in(1,2,3)and data[1]==0 and data[2]in(51,85):
            if data[:4]==bytes([3,0,51,26]) and self.integral_expected is not None:
                require(self.armed_at is None or self.coff is not None,'Integral reply during activation')
                self.integral_replies.append(dict(ns=ns,raw=struct.unpack('<I',data[4:])[0]))
            if data[:4]==bytes([3,0,51,10])and self.maintenance is not None:
                x=self.maintenance
                # TX and RX topics may be delivered in either callback order.
                # Completion joins both acquisition timestamps, never arrival order.
                require(ns*1e-9>=x['start']and struct.unpack('<I',data[4:])[0]==x['mode'],
                        'Maintenance mode readback mismatch')
                x['readback_ns']=ns
            return
        pc=(data[1]<<8)|data[2];vc=(data[3]<<4)|(data[4]>>4);tc=((data[4]&15)<<8)|data[5]
        v=-50+vc*100/4095;t=-10+tc*20/4095;status=data[0]>>4
        previous=self.latest.get(axis)
        row=dict(ns=ns,pc=pc,status=status,velocity=v,torque=t,mos=data[6],rotor=data[7])
        self.latest[axis]=row
        if status!=0:self.tail_first={}
        elif self.tail_after_ns is not None and self.maintenance is None and ns>=self.tail_after_ns:self.tail_first.setdefault(axis,ns)
        if axis not in self.origins:self.origins[axis]=pc
        travel=abs(((pc-self.origins[axis]+32768)%65536-32768)*POSITION_BIN)
        for name,value in [('velocity',abs(v)),('torque',abs(t)),('travel',travel)]:
            self.maxima[axis][name]=max(self.maxima[axis][name],value)
        require(previous is None or ns>previous['ns'],'Non-increasing feedback acquisition time')
        if self.watching:
            require(0<=now-ns*1e-9<.020,'Raw feedback callback older than20ms')
            gap_ns=0 if previous is None else ns-previous['ns']
            if gap_ns>20000000:
                if self.maintenance is not None:self.maintenance['strict_since']=None
                if self.tail_after_ns is not None:self.tail_first={}
            limit=50000000 if self.maintenance_allows_age(axis,now)else 20000000
            require(gap_ns<=limit,'Raw feedback gap exceeded maintenance50ms/normal20ms')
        if self.maintenance is not None:require(status==0,'Unexpected enable during disabled maintenance')
        require(status in(0,1),'Motor reports fault')
        require(status==0 or self.enabled_allowed(axis),'Unrequested axis enable')
        require(abs(v)<=self.velocity_limits[axis],f'Measured velocity exceeded{self.velocity_limits[axis]}rad/s')
        require(abs(t)<=.8,'Measured torque exceeded0.8Nm')
        require(travel<=.015,'Measured travel exceeded15mrad')
        require(max(data[6:])<(48 if axis==3 else 50),'Motor temperature boundary')
        if axis==3 and status==1:
            self.seen_enabled=True
            require(self.coff is None,'C became active after confirmed disabled feedback')
            require(self.fd is None or ns-self.fd<=50000000,'C still active50ms after FD')
        if axis==3 and status==0 and self.fd is not None and ns>=self.fd and self.coff is None:self.coff=ns

    def tick(self,now):
        if self.maintenance is not None:require(now<=self.maintenance['deadline'],'Disabled maintenance deadline500ms')
        if self.watching:
            require(len(self.latest)==3 and all(0<=now-v['ns']*1e-9<(.05 if self.maintenance_allows_age(a,now)else .020)
                    for a,v in self.latest.items()),'Independent raw feedback missing/stale maintenance50ms/normal20ms')
        self.activation_deadlines(now)
        if self.fd is not None and self.coff is None:
            require(now-self.fd*1e-9<=.05,'Fresh disabled RX deadline50ms')
        if self.fresh_off(now):
            if self.off_since is None:self.off_since=now
        else:self.off_since=None

    def untasked_activation_limit(self):return .1

    def activation_deadlines(self,now):
        if self.armed_at is not None and self.coff is None:
            require(now-self.armed_at<=1.5+self.extra,'Independent finite MOVE activation deadline')
        if self.fc is not None and self.fd is None:
            if self.task_at is None:require(now-self.fc*1e-9<=self.untasked_activation_limit(),'Untasked activation deadline')
            else:
                require(now-self.task_at<=1.3+self.extra,'Finite MOVE completion FD deadline')
                require(self.task_seen_at is not None or now-self.task_at<=.05,'Planned MOVE not independently observed50ms')

    def summary(self):
        return deepcopy(dict(failure=self.failure,duration=self.duration,armed_at=self.armed_at,anchor=self.anchor,fc_ns=self.fc,fd_ns=self.fd,
                    coff_ns=self.coff,enable_count=self.enable_count,targets_before=self.targets_before,
                    targets_after=self.targets_after,first_target=self.first_target,seen_enabled=self.seen_enabled,
                    maxima=self.maxima,mode_writes=self.mode_writes,off_since=self.off_since,
                    tail_after_ns=self.tail_after_ns,tail_first=self.tail_first,
                    task_id=self.task_id,task_at=self.task_at,endpoint=self.endpoint,task_seen_at=self.task_seen_at,
                    maintenance=self.maintenance,maintenance_history=self.maintenance_history,
                    integral_expected=self.integral_expected,integral_queries=self.integral_queries,integral_replies=self.integral_replies,
                    velocity_limits=self.velocity_limits))
