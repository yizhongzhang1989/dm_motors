"""Disabled-only fixed C speed Kp1.5 comparison, requiring KI=0.
Restores Kp before the separate original KI restore. Never enables or owns a lease."""
from pathlib import Path
import argparse, json, math, os, struct, time
from native_mode4_move_proof import MoveProof, FD, require

ORIGINAL=997444414
CANDIDATE=struct.unpack('<I',struct.pack('<f',1.5*struct.unpack('<f',struct.pack('<I',ORIGINAL))[0]))[0]
READS=(9,10,24,25,26,27,28,32)
EXPECTED={9:2000,24:struct.unpack('<I',struct.pack('<f',1000.))[0],26:0,
          27:struct.unpack('<I',struct.pack('<f',54.))[0],28:0,
          32:struct.unpack('<I',struct.pack('<f',40.))[0]}

def check_inventory(values,action):
    require(set(values)==set(READS),'Gain inventory incomplete')
    require(all(values[k]==v for k,v in EXPECTED.items()),'Unrelated C gain/watchdog/bandwidth changed')
    require(values[10]in((1,)if action=='apply'else(1,4)),'Gain transaction requires disabled supported mode')
    require(values[25]in((ORIGINAL,)if action=='apply'else(CANDIDATE,ORIGINAL)),'C25 baseline changed')

def transaction(io,action):
    require(action in('apply','restore'),'Unknown gain action')
    before=io.read();check_inventory(before,action)
    wanted=CANDIDATE if action=='apply'else ORIGINAL
    wrote=before[25]!=wanted
    if wrote:io.write(wanted)
    after=io.read()
    require(set(after)==set(before)and all(after[k]==before[k]for k in before if k!=25),
            'Unrelated parameter changed during C25 transaction')
    require(after[25]==wanted,'C25 independent final readback mismatch')
    return dict(before=before,after=after,wrote=wrote,action=action)

class GainProof(MoveProof):
    def __init__(self,action):
        super().__init__();require(action in('apply','restore'),'Unknown action')
        self.action=action;self.wanted=CANDIDATE if action=='apply'else ORIGINAL
        self.write_admitted=False;self.gain_writes=[]
        self.gain_phase=None;self.gain_history=[]

    def begin_gain_phase(self,now):
        require(self.gain_phase is None and self.fresh_off(now),'Gain maintenance needs fresh disabled feedback')
        self.gain_phase=dict(start=now,deadline=now+.5)

    def maintenance_allows_age(self,axis,now):
        return (axis==3 and self.gain_phase is not None and now<=self.gain_phase['deadline']
                and len(self.latest)==3 and all(v['status']==0 for v in self.latest.values()))

    def tick(self,now):
        if self.gain_phase is not None:require(now<=self.gain_phase['deadline'],'Gain maintenance500ms deadline')
        super().tick(now)

    def summary(self):
        return dict(super().summary(),gain_phase=self.gain_phase,gain_history=list(self.gain_history))

    def frame(self,kind,can_id,data,ns,now):
        d=bytes(data)
        if kind=='TX':
            if d==FD:return super().frame(kind,can_id,d,ns,now)
            require(can_id==2047 and len(d)==8 and d[0]in(1,2,3)and d[1]==0,'Gain-only TX route')
            if d[2]==85:
                require(self.write_admitted and self.gain_phase is not None and now<=self.gain_phase['deadline']
                        and not self.gain_writes and self.fresh_off(now),
                        'Gain write requires unique admission and fresh disabled feedback')
                require(d==bytes([3,0,85,25])+struct.pack('<I',self.wanted),'Gain write outside C25 exact value')
                self.gain_writes.append(ns);return
            require(d[2]in(51,204),'Gain helper forbids mode, zero, Flash and control writes')
            if d[2]==51 and d[3]in READS:
                require(d[0]==3 and d[4:]==bytes(4),'Gain read route/value changed');return
        # Every actual feedback frame must be disabled, including startup.
        if kind=='RX'and can_id==0 and len(d)==8 and not(d[0]in(1,2,3)and d[1]==0 and d[2]in(51,85)):
            require(d[0]in(1,2,3),'Gain transaction observed active/fault feedback')
        return super().frame(kind,can_id,d,ns,now)

def run(c):
    from native_mode4_move import Observation,sha,write
    require(c['action']in('apply','restore')and c['current_release']is False,'Invalid disabled gain configuration')
    env=json.loads(Path(c['environment']['path']).read_text())
    require(sha(c['environment']['path'])==c['environment']['sha256']and dict(os.environ)==env,'Gain environment changed')
    require(str(c['domain'])==os.environ.get('ROS_DOMAIN_ID')and os.environ.get('ROS_LOCALHOST_ONLY')=='0','Gain domain mismatch')
    for ref in c['pins']:require(sha(ref['path'])==ref['sha256'],'Gain source pin changed')
    if c['private']:require(c['domain']==209 and not c['hardware_admission'],'Private gain isolation missing')
    else:
        require(c['domain']==0 and c['hardware_admission'],'Gain hardware validation missing')
        import sys
        sys.path[:0]=[c['support_directory'],str(Path(c['support_directory'])/'resume-20261118-contact')]
        import root_session410_ABC_native_observer_support as z
        z.fresh();require(z.D['epoch']==c['epoch'],'Gain deployment changed')
        ref=c['gain_validation'];v=json.loads(Path(ref['path']).read_text())
        require(sha(ref['path'])==ref['sha256']and v['passed']and v['gain_source_sha256']==sha(__file__),
                'Gain helper private validation missing')
    out=Path(c['output']);out.mkdir()
    class GainObservation(Observation):
        def __init__(self):
            super().__init__(c,'parent');self.p=GainProof(c['action'])
        def send(self,axis,kind,operation=0,**values):
            stop=kind==2 and operation==2 and not values
            query=axis==3 and operation==0 and(kind in(4,5)or(kind==3 and values==dict(addresses=list(READS))))
            change=(axis==3 and kind==3 and operation==0 and self.p.write_admitted and
                    values==dict(addresses=[25],raw_values=[self.p.wanted],write=True))
            require(stop or query or change,'Gain helper API forbids lease, mode, reset, ENABLE or targets')
            if not change:return super().send(axis,kind,operation,**values)
            self.sequence+=1
            msg=self.Request(client_id=self.source,request_id=self.sequence,valid_for=.1,kind=3,**values)
            msg.header.stamp=self.node.get_clock().now().to_msg()
            d=dict(axis=axis,kind=kind,operation=0,request=self.convert(msg),at=time.monotonic())
            self.controls.append(d);self.record('request',d);self.pubs[axis].publish(msg);return self.sequence
        def check_state_flags(self,axis,d,now):
            require(not d['host_fault']and not d['device_fault'],'Gain State fault')
            require(d['phase']==d['status']==0 and not d['target_active']and not d['task_active']and not d['active_source'],
                    'Gain State not disabled')
            if c['action']=='apply':require(not d['output_inhibited'],'Apply requires clear disabled State')
    o=GainObservation();passed=False;failure=None;details=None;deadline=time.monotonic()+16.
    def wait(pred,limit):
        end=min(deadline,time.monotonic()+limit)
        while True:
            o.pump();require(o.p.failure is None,o.p.failure)
            if pred():return
            require(time.monotonic()<end,'Gain helper finite wait expired');time.sleep(.0002)
    def call(kind,**values):
        seq=o.send(3,kind,**values)
        wait(lambda:any(v['value']['request_id']==seq and v['value']['kind']==kind for v in o.replies),.5)
        rr=[v['value']for v in o.replies if v['value']['request_id']==seq and v['value']['kind']==kind]
        require(rr and all(v==rr[0]for v in rr)and rr[0]['success'],'Gain request rejected');return rr[0]
    def done(op):
        end=time.monotonic()+.5
        while True:
            r=call(5,operation_id=op)
            if r['state']==1:return r
            require(r['state']==0 and time.monotonic()<end,'Gain operation rejected/expired');time.sleep(.002)
    class IO:
        def finish_phase(self):
            stable=[None]
            def settled():
                now=time.monotonic()
                if not o.ready():stable[0]=None;return False
                if stable[0]is None:stable[0]=now
                return now-stable[0]>=.05
            wait(settled,.5)
            o.p.gain_history.append(dict(o.p.gain_phase,end=time.monotonic()))
            o.p.gain_phase=None
        def read(self):
            o.p.begin_gain_phase(time.monotonic())
            r=call(3,addresses=list(READS));require(len(r['operation_ids'])==len(READS),'Gain readbatch size')
            values={}
            for address,op in zip(READS,r['operation_ids']):
                v=done(op);require(v['address']==address,'Gain read address changed');values[address]=v['raw_value']
            self.finish_phase();return values
        def write(self,raw):
            wait(lambda:o.ready()and all(abs(v['velocity'])<=.1 for v in o.p.latest.values()),2.)
            o.p.begin_gain_phase(time.monotonic())
            o.p.write_admitted=True
            r=call(3,addresses=[25],raw_values=[raw],write=True)
            require(len(r['operation_ids'])==1,'C25 writebatch size')
            v=done(r['operation_ids'][0]);require(v['address']==25 and v['raw_value']==raw,'C25 write readback differs')
            self.finish_phase()
    try:
        wait(lambda:o.ready(1 if c['action']=='apply'else None),6.)
        until=time.monotonic()+2.;wait(lambda:time.monotonic()>=until,2.5)
        call(4);o.p.watching=True
        details=transaction(IO(),c['action'])
        wait(lambda:o.ready(),2.);o.p.begin_tail(time.monotonic());wait(lambda:o.p.tail_span(time.monotonic())>=2.1,2.5)
        require(len(o.p.gain_writes)==int(details['wrote']),'Gain wire write count differs')
        passed=True
    except BaseException as e:
        failure=repr(e);o.p.fail(failure);o.stop()
    finally:o.close(out,dict(passed=passed,error=failure,details=details,gain_writes=o.p.gain_writes,
        disabled_only=True,no_enable=True,action=c['action']))
    return 0 if passed else 1

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--config',required=True,type=Path)
    args=ap.parse_args();raise SystemExit(run(json.loads(args.config.read_text())))
