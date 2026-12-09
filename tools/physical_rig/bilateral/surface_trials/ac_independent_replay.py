"""Synthetic full lifecycle replay for both passive observers; no motor I/O.

Constant positions deliberately test protocol/guard plumbing, not physical
movement, stability, force or usability. All normal intervals retain their
actual durations, without wall-clock sleeps.
"""
import copy
import json
from ac_independent_proof import ACProof, A_TARGET, A_CODES, ZERO, FC, FD
from c26_base import FIRST, FIRST_CODES, raw_tuple
from test_ac_independent_proof import config, target, reply, wire, encode, feedback


class Replay:
    def __init__(self):
        c=config(); c['origins']={'1':6.458,'2':-334.435,'3':FIRST['position']}
        c['native_entry']={a:dict(position=c['origins'][str(a)],tolerance=25/65535)for a in (1,3)}
        self.proofs=[ACProof(c,1.),ACProof(c,1.)]
        self.time=1.;self.count=0;self.seq={1:0,3:0};self.native_count=0
        self.enabled={a:False for a in (1,2,3)};self.active={a:False for a in (1,2,3)}
        self.neutral=False;self.frames={1:ZERO,3:ZERO};self.values={1:A_TARGET,3:FIRST}
        self.legacy=dict(c['legacy_witness'],phase=0,stop_confirmed=True,
                         disturbance_active=False,angle_offset_active=False,angle_offset_ramping=False,
                         disturbance_remaining=0.,disturbance_torque=0.,disturbance_torque_a=0.,disturbance_torque_b=0.,
                         angle_offset_applied=0.,angle_offset_remaining=0.)
        self.bus=dict(epoch=1,ready=True,endpoint_ready=True,maintenance_owner='',group_faults=0,
                      client_faults=[0,0,0],observer_dropped=0,client_names=['c','a','b'],client_tokens=[3,1,2])
        self.config=c
        self.publish(1.)

    def send(self, method, *args):
        for p in self.proofs:
            p.dispatch(method,*copy.deepcopy(args))
            if p.failure:
                raise AssertionError((method,self.time,p.failure))

    def phase(self, kind, t, metadata=None):
        self.time=t
        observed = max(t, metadata['observed']) if kind.endswith('_START') else t
        self.send('phase',kind,t,metadata,observed+.000001)

    def compact(self,a,t):
        ident=self.config['identities'][a]
        pos=self.config['origins'][str(a)] if a!=2 else 0.
        pc=round((pos+12.5)*65535/25);vc=2047;tc=2047
        data=[a|(16 if self.enabled[a]else 0),pc>>8,pc&255,vc>>4,((vc&15)<<4)|(tc>>8),tc&255,23,22]
        ns=round(t*1e9);rx=ns*1e-9
        raw=dict(can_id=0,received_steady=ns,length=8,fd=False,error=False,extended=False,rtr=False,data=data)
        f=feedback(a,rx,self.count,self.active[a])
        f.update(native_position=-12.5+pc*25/65535,velocity=-50+vc*100/4095,torque=-10+tc*20/4095,
                 position=self.config['origins'][str(a)],absolute_position=self.config['origins'][str(a)],
                 applied_target_sequence=self.seq.get(a,0)if self.active[a]else 0)
        return raw,f

    def publish(self,t, native=False, tick=True):
        self.time=t;self.count+=1
        self.send('bus_status',self.bus,t)
        self.send('legacy_state',self.legacy,t)
        for a in (1,3):
            if self.enabled[a]:self.send('tx',wire(self.frames[a],t-.0001,a),t)
        for a in (1,2,3):
            raw,f=self.compact(a,t-.00005)
            self.send('rx',raw,t)
            self.send('feedback',a,f,t)
            s=dict(self.config['identities'][a],phase=2 if self.enabled[a]else 0,status=int(self.enabled[a]),
                   ready=True,host_fault=False,device_fault=False,control_owner='',task_active=False,
                   active_source=('a'if a==1 else'c')if self.active[a]else'',target_active=self.active[a],
                   output_inhibited=self.neutral and a==3 and self.enabled[a],
                   error='Source requested neutral output'if self.neutral and a==3 and self.enabled[a]else'',
                   feedback_fresh=True,absolute_position_valid=True,feedback_receive_time=f['receive_time'],
                   feedback_count=self.count,mos_temperature=23,rotor_temperature=22,velocity=f['velocity'],
                   accepted_target_sequence=self.seq.get(a,0),applied_target_sequence=self.seq.get(a,0)if self.active[a]else 0,
                   active_target=copy.deepcopy(self.values.get(a,dict(A_TARGET))))
            self.send('state',a,s,t)
        if native:
            self.native_count+=1
            for a in (1,3):
                import struct
                pos=struct.unpack('<f',struct.pack('<f',self.config['native_entry'][a]['position']))[0]
                n=dict(state=1,valid=True,session_locked=False,device_sample_time_known=False,message='',
                       source_id='a'if a==1 else'c',motor_id=a,task_id=0,observation_id=self.native_count,
                       observation_epoch=1,bus_epoch=1,profile='j4310_v12',direction=1.,software_offset=0.,
                       mapping_p=12.5,mapping_v=50.,mapping_t=10.,raw_value=struct.unpack('<I',struct.pack('<f',pos))[0],
                       native_position=pos,requested_steady=round((t-.00004)*1e9),tx_steady=round((t-.00003)*1e9),
                       rx_steady=round((t-.00002)*1e9),completed_steady=round((t-.00001)*1e9),
                       completed_count=self.native_count,missed_slots=0)
                self.send('native',a,n,t)
        if tick:self.send('tick',t)

    def target(self,a,t,success):
        self.seq[a]+=1;seq=self.seq[a];source='a'if a==1 else'c'
        row=target(seq,t,source);row['target']=dict(self.values[a])
        self.send('target',a,row,t)
        r=reply(seq,t+.00001,success,''if success else'target requires confirmed enabled motor and matching mode',source)
        self.send('reply',a,r,t+.00001)
        if seq>2:self.active[a]=True
        d=dict(last_sequence=seq,request_id=seq,probe_count=seq,stamp_sec=row['header']['stamp']['sec'],
               stamp_nanosec=row['header']['stamp']['nanosec'])
        return dict(type='PROBED'if seq==1 else'CHECKED',client_id=source,valid_for=.05,axes={str(a):d})

    def operation(self,a,op,t,request_id):
        source='a'if a==1 else'c'
        row=dict(client_id=source,kind=2,operation=op,request_id=request_id,valid_for=.05,
                 source_stamp_ns=round(t*1e9),source_now_ns=round(t*1e9))
        self.send('control',a,row,t)
        r=dict(client_id=source,kind=2,request_id=request_id,success=True,message='',state=0,operation_id=1,
               source_stamp_ns=round((t+.0001)*1e9),source_now_ns=round((t+.0001)*1e9))
        self.send('reply',a,r,t+.0001)

    def prepare(self):
        meta={a:{}for a in (1,3)}
        for t,kind in [(1.002,'probe'),(1.004,'check')]:
            for a in (1,3):meta[a][kind]=self.target(a,t,False)
            self.publish(t+.0002)
        self.phase('A_DISCOVERY',1.005,meta[1]);self.phase('C_DISCOVERY',1.006,meta[3])
        from ac_independent_exchange import expected_configuration
        for a in (1,2,3):
            source=self.config['stop_sources'][0] if a==2 else self.config['a_source'] if a==1 else self.config['c_source']
            request=dict(client_id=source,kind=4,request_id=50+a,valid_for=.3,
                         source_stamp_ns=1006200000,source_now_ns=1006200000)
            result=dict(client_id=source,kind=4,request_id=50+a,success=True,ready=True,simulated=False,
                        name='motor_'+str(a),profile='j4310_v12',backend='serial',control_rate=500.,modes=[1],
                        configuration=expected_configuration(a),source_stamp_ns=1006300000,source_now_ns=1006300000)
            self.send('control',a,request,1.0062)
            self.send('reply',a,result,1.0063)
        self.phase('ARM',1.007)
        for a,name in [(1,'A'),(3,'C')]:self.phase(name+'_ENABLE',1.008)
        for a in (1,3):
            self.operation(a,1,1.0081,100)
            self.send('tx',wire(ZERO,1.0082,a),1.0083)
            self.send('tx',wire(FC,1.0084,a),1.0085)
            self.enabled[a]=True
        self.publish(1.010)
        for a,name in [(1,'A'),(3,'C')]:self.phase(name+'_ARM',1.012)
        for a in (1,3):
            self.target(a,1.0121,True);self.frames[a]=encode(A_CODES if a==1 else FIRST_CODES)
        self.publish(1.014,native=True)
        for p in self.proofs:assert p.a.prepared and p.c26.prepared_snapshot
        for name in ['A','C']:
            self.phase(name+'_START',1.016,dict(armed=1.0121,started=1.017,observed=1.0171))
        return self

    def run(self):
        self.prepare()
        end=27.017;zero=end+.001;fd=zero+.102
        c_off=a_fence=a_off=None
        for k in range(1,16650):
            t=round(1.016+ k*.002,9)
            if t<end:
                for a in (1,3):self.target(a,t-.0003,True)
            elif a_off is None:
                self.target(1,t-.0003,True)
            if end<t<=zero+.0000001:
                self.operation(3,10,end+.0001,1<<62)
                self.frames[3]=ZERO;self.active[3]=False;self.neutral=True
            if abs(t-fd)<1e-8:
                self.phase('C_FD',t-.0002)
                self.operation(3,2,t-.00015,101)
                self.send('tx',wire(FD,t-.0001,3),t)
                self.enabled[3]=False
            if c_off is not None and a_fence is None and t>=c_off+5.002:
                self.phase('A_FD',t-.0002)
                a_fence=t-.0002
                self.operation(1,2,t-.00015,101)
                self.send('tx',wire(FD,t-.0001,1),t)
                # Harmless B FD anchors the final same-acquisition proof.
                self.send('control',2,dict(client_id='parent_stop',kind=2,operation=2),t)
                self.send('tx',wire(FD,t-.0001,2),t)
                self.enabled[1]=False;self.active[1]=False
            self.publish(t,native=t<end and k%4==0)
            if c_off is None and self.proofs[0].off.axes[3]['matched']:
                c_off=self.proofs[0].off.axes[3]['matched']['receive_time']
            if a_fence is not None and a_off is None and self.proofs[0].off.axes[1]['matched']:
                a_off=self.proofs[0].off.axes[1]['matched']['receive_time']
                self.phase('A_OFF',t+.0002,dict(receive_time=a_off,producer_received=t+.0002))
            if all(p.finished is not None for p in self.proofs):break
        assert all(p.finished and p.failure is None and p.c26.coverage()['qualified']for p in self.proofs)
        assert self.proofs[0].report()==self.proofs[1].report()
        return dict(completed=True,synthetic_only=True,hardware_admission=False,
                    simulated_duration=self.time-1.,observers=2,full_tail_seconds=self.proofs[0].off.report()['duration'],
                    native_coverage=self.proofs[0].c26.coverage(),proof=self.proofs[0].report())


if __name__=='__main__':
    import sys
    result=Replay().run()
    if len(sys.argv)>1:
        from pathlib import Path
        with Path(sys.argv[1]).open('x')as f:json.dump(result,f,indent=2);f.write('\n')
    print(json.dumps({k:v for k,v in result.items()if k not in ('proof','native_coverage')}))
