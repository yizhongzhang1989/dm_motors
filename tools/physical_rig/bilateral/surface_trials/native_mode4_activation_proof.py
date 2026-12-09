"""Pure CAN proof for one C-axis position-hold activation, never an I/O API."""
import math
import struct

FD=bytes([255]*7+[253])
FC=bytes([255]*7+[252])
POSITION_BIN=25/65535


def require(value,message):
    if not value:
        raise RuntimeError(message)


class HoldProof:
    def __init__(self):
        self.latest={};self.origins={};self.last_ns={};self.failure=None
        self.armed_at=None;self.anchor=None;self.first_target=None
        self.fc=None;self.fd=None;self.coff=None;self.enable_count=0
        self.targets_before=0;self.targets_after=0;self.mode_writes=[]
        self.off_since=None;self.maxima={i:dict(velocity=0.,torque=0.,travel=0.)for i in(1,2,3)}
        self.watching=False;self.seen_enabled=False
        self.tail_after_ns=None;self.tail_first={}

    def fail(self,message):
        if self.failure is None:self.failure=str(message)

    def arm(self,now,anchor):
        require(self.armed_at is None,'Repeated ARM')
        require(self.fresh_off(now),'ARM requires fresh independent ABC disabled feedback')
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
        require(axis==3 and state['mode']==4 and state['error']=='command publisher timeout'
                and not state['target_active']and not state['task_active']
                and self.fc is not None and self.fd is not None
                and 0<=now-self.fd*1e-9<=.05
                and((state['phase']==3 and state['status']in(0,1))
                    or(state['phase']==0 and state['status']==0 and self.coff is not None)),
                'Output inhibition outside observed command-expiry withdrawal')

    def frame(self,kind,can_id,data,ns,now):
        data=bytes(data)
        require(len(data)==8 and ns>0,'Malformed CAN frame')
        if kind=='TX':
            if can_id in {i+256*j for i in(1,2,3)for j in range(4)} and data==FD:
                if self.fc is not None and can_id==0x303 and self.fd is None:self.fd=ns
                return
            if can_id==0x303:
                require(self.armed_at is not None and ns*1e-9>=self.armed_at,'C command before ARM')
                require(self.fd is None,'C output resumed after FD')
                if data==FC:
                    require(self.fc is None and self.first_target is not None,'FC requires unique preceding bounded target')
                    self.fc=ns;self.enable_count+=1
                    return
                q,v,current=struct.unpack('<fHH',data)
                require(math.isfinite(q) and abs(q-self.anchor)<=2*POSITION_BIN,'Activation absolute position changed')
                require((v,current)==(2,600),'Activation velocity/current codes changed')
                if self.first_target is None:self.first_target=data.hex()
                require(data.hex()==self.first_target,'Hold target bytes changed')
                if self.fc is None:self.targets_before+=1
                else:self.targets_after+=1
                return
            require(can_id==2047 and data[0]in(1,2,3)and data[1]==0,'Unexpected control route')
            if data[2]==204:require(data[3:]==bytes(5),'Malformed query');return
            if data[2]==51:
                require(data[3]in(7,9,10,16,20,21,22,23,32,80,81)and data[4:]==bytes(4),'Unexpected register read')
                return
            require(data[:4]==bytes([3,0,85,10]),'Forbidden RAM/zero/Flash write')
            mode=struct.unpack('<I',data[4:])[0]
            require(mode in(1,4)and self.fresh_off(now),'Mode change outside fresh disabled state')
            require((mode==4 and self.armed_at is None)or(mode==1 and(self.fc is None or self.coff is not None)),
                    'Mode change during activation')
            self.mode_writes.append(dict(mode=mode,ns=ns))
            return
        require(kind=='RX'and can_id==0,'Unexpected CAN receive route')
        axis=data[0]&15
        require(axis in(1,2,3),'Unexpected motor ID')
        if data[0]in(1,2,3)and data[1]==0 and data[2]in(51,85):return
        pc=(data[1]<<8)|data[2];vc=(data[3]<<4)|(data[4]>>4);tc=((data[4]&15)<<8)|data[5]
        v=-50+vc*100/4095;t=-10+tc*20/4095;status=data[0]>>4
        previous=self.latest.get(axis)
        row=dict(ns=ns,pc=pc,status=status,velocity=v,torque=t,mos=data[6],rotor=data[7])
        self.latest[axis]=row
        if status!=0:self.tail_first={}
        elif self.tail_after_ns is not None and ns>=self.tail_after_ns:self.tail_first.setdefault(axis,ns)
        if axis not in self.origins:self.origins[axis]=pc
        travel=abs(((pc-self.origins[axis]+32768)%65536-32768)*POSITION_BIN)
        for name,value in [('velocity',abs(v)),('torque',abs(t)),('travel',travel)]:
            self.maxima[axis][name]=max(self.maxima[axis][name],value)
        require(previous is None or ns>previous['ns'],'Non-increasing feedback acquisition time')
        if self.watching:
            require(0<=now-ns*1e-9<.020,'Raw feedback callback older than20ms')
            require(previous is None or(ns-previous['ns'])<=20000000,'Raw feedback gap exceeded20ms')
        require(status in(0,1),'Motor reports fault')
        require(status==0 or(axis==3 and self.armed_at is not None),'Unrequested axis enable')
        require(abs(v)<=.1,'Measured velocity exceeded0.1rad/s')
        require(abs(t)<=.8,'Measured torque exceeded0.8Nm')
        require(travel<=.003,'Measured travel exceeded3mrad')
        require(max(data[6:])<(48 if axis==3 else 50),'Motor temperature boundary')
        if axis==3 and status==1:
            self.seen_enabled=True
            require(self.coff is None,'C became active after confirmed disabled feedback')
            require(self.fd is None or ns-self.fd<=50000000,'C still active50ms after FD')
        if axis==3 and status==0 and self.fd is not None and ns>=self.fd and self.coff is None:self.coff=ns

    def tick(self,now):
        if self.watching:require(self.fresh(now),'Independent raw feedback missing/stale20ms')
        if self.armed_at is not None and self.coff is None:
            require(now-self.armed_at<=.3,'Independent activation deadline300ms')
        if self.fc is not None and self.fd is None:
            require(now-self.fc*1e-9<=.17,'Command-timeout FD deadline170ms')
        if self.fd is not None and self.coff is None:
            require(now-self.fd*1e-9<=.05,'Fresh disabled RX deadline50ms')
        if self.fresh_off(now):
            if self.off_since is None:self.off_since=now
        else:self.off_since=None

    def summary(self):
        return dict(failure=self.failure,armed_at=self.armed_at,anchor=self.anchor,fc_ns=self.fc,fd_ns=self.fd,
                    coff_ns=self.coff,enable_count=self.enable_count,targets_before=self.targets_before,
                    targets_after=self.targets_after,first_target=self.first_target,seen_enabled=self.seen_enabled,
                    maxima=self.maxima,mode_writes=self.mode_writes,off_since=self.off_since,
                    tail_after_ns=self.tail_after_ns,tail_first=self.tail_first)
