"""Exercise the complete frozen owner/collector with explicit synthetic I/O.

Every output resembling an acquisition lives in a deleted temporary directory.
Only the software review persists. No ROS initialization or network I/O occurs.
"""
import argparse
import contextlib
import copy
import hashlib
import io
import json
from pathlib import Path
import socket
import struct
import sys
import tempfile
import time
import types
from unittest.mock import patch


def reference(p):
    return dict(path=str(Path(p).resolve()),sha256=hashlib.sha256(Path(p).read_bytes()).hexdigest())


def plain(value):
    if isinstance(value,dict):return {k:plain(v)for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [plain(v)for v in value]
    if hasattr(value,'__dict__'):return plain(vars(value))
    return value


class Message:
    def __init__(self,**kwargs):
        self.header=types.SimpleNamespace(stamp=None)
        self.__dict__.update(kwargs)


class Handle:
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def take_message(self,*args):return None


class Simulation:
    def __init__(self,snapshot,mode):
        self.now=time.monotonic();self.base=copy.deepcopy(snapshot);self.mode=mode
        self.started=self.now;self.status_sent=False
        self.boundary=None;self.boundary_reads={'before':0,'after':0}
        self.callbacks={};self.operations={};self.request_kinds=[];self.nodes_created=0
        self.init_count=0;self.shutdown_count=0;self.destroy_count=0
        self.fresh_calls=0;self.declared_fixture=True

    def fresh(self):
        self.fresh_calls+=1;self.now+=.0001;value=copy.deepcopy(self.base)
        if self.boundary:self.boundary_reads[self.boundary]+=1
        count=self.boundary_reads.get(self.boundary,0)
        skew=(self.mode=='both_skew' and self.boundary is not None and count==1
              or self.mode=='after_exhaust' and self.boundary=='after'
              or self.mode=='before_drift' and self.boundary=='before'
              or self.mode=='after_fault' and self.boundary=='after')
        value['checked_at']=self.now
        for port,item in value['snapshot'].items():
            item['state_time']=self.now-.0001
            if port in ('8081','8082','8088'):
                delay=.014 if skew and port=='8081'else .0001
                item['state']['feedback_receive_time']=self.now-delay;item['state']['feedback_age']=delay
        if self.mode=='before_drift' and self.boundary=='before':
            state=value['snapshot']['8081']['state'];state['native_position']=(round((state['native_position']+12.5)*65535/25)+3)*25/65535-12.5
        if self.mode=='after_fault' and self.boundary=='after':value['snapshot']['8082']['state']['host_fault']=True
        return value

    def deliver(self,topic,value):
        for callback in self.callbacks.get(topic,[]):callback(value)

    def raw(self,kind,can_id,data):
        self.now+=.000002
        stale=.03 if self.mode=='stale_raw' and kind=='RX' and can_id==0 else 0.
        self.deliver('/can/main/'+('tx_observed'if kind=='TX'else'rx'),Message(
            can_id=can_id,data=list(data),length=8,channel=0,fd=False,brs=False,extended=False,rtr=False,error=False,
            received_steady=round((self.now-stale)*1e9)))

    def spin(self,*args,**kwargs):
        self.now+=.0004
        if self.mode in ('missing_broker','silent_broker') or self.mode=='delayed_broker' and self.now-self.started<3.:
            return
        for axis,port in ((1,'8081'),(2,'8082'),(3,'8088')):
            if self.mode=='missing_axis' and axis==3:continue
            code=round((self.base['snapshot'][port]['state']['native_position']+12.5)*65535/25)
            self.raw('TX',2047,bytes([axis,0,204,0,0,0,0,0]))
            self.raw('RX',0,bytes([axis,code>>8,code&255,127,247,255,25,25]))
        if self.mode=='missing_status' or self.mode=='stale_status' and self.status_sent:return
        self.status_sent=True
        self.deliver('/can/main/status',Message(backend='serial',clients=3,ready=True,endpoint_ready=True,
            error='synthetic fault'if self.mode=='bad_status'else'',client_errors=[],group_faults=[],client_rx_ready=[True]*3,heartbeat_sequences=[1]*3,
            client_faults=[False]*3,maintenance_owner='',all_quiet=True,client_quiet=[True]*3,epoch=1234567))

    def publish(self,axis,message):
        kind=message.kind;self.request_kinds.append(kind)
        if self.mode=='overall_timeout':self.now+=.12
        if kind not in (3,4,5):raise AssertionError('Non-read-only request in software fixture')
        reply=dict(client_id=message.client_id,request_id=message.request_id,kind=kind,success=True,message='capabilities')
        if kind==3:
            assert message.write is False and message.addresses==[80,81]
            ids=[]
            for address in (80,81):
                operation=len(self.operations)+1;ids.append(operation)
                port={1:'8081',3:'8088'}[axis];value=self.base['snapshot'][port]['state']['position']
                raw=struct.unpack('<I',struct.pack('<f',value))[0]
                self.operations[operation]=(axis,address,raw)
                self.raw('TX',2047,bytes([axis,0,51,address,0,0,0,0]))
                self.raw('RX',0,bytes([axis,0,51,address])+struct.pack('<I',raw))
            reply['operation_ids']=ids
        elif kind==5:
            found,address,raw=self.operations[message.operation_id];assert found==axis
            reply.update(address=address,raw_value=raw,state=1,message='fresh register readback')
        self.deliver(f'/motor_{axis}/control_result',Message(**reply))

    def create_node(self,*args,**kwargs):
        self.nodes_created+=1;simulation=self
        class Node:
            def create_subscription(self,typ,topic,callback,qos):
                simulation.callbacks.setdefault(topic,[]).append(callback)
                return types.SimpleNamespace(topic_name=topic,handle=Handle(),msg_type=typ,raw=False)
            def create_publisher(self,typ,topic,qos):
                axis=int(topic.split('/')[1].split('_')[1])
                return types.SimpleNamespace(get_subscription_count=lambda:1,publish=lambda message:simulation.publish(axis,message))
            def count_publishers(self,topic):
                if topic.startswith('/can/') and (simulation.mode=='missing_broker' or simulation.mode=='delayed_broker' and simulation.now-simulation.started<3.):return 0
                if topic.startswith('/motor_') and simulation.mode=='stale_status' and simulation.now-simulation.started<.25:return 0
                return 1
            def get_clock(self):return types.SimpleNamespace(now=lambda:types.SimpleNamespace(to_msg=lambda:dict(sec=0,nanosec=0)))
            def destroy_node(self):simulation.destroy_count+=1
        return Node()


def run_case(spec,mode):
    from prepare_unloaded_task import prepare_entry
    from prepare_unloaded_profile import put
    import unloaded_entry_owner as owner
    import disabled_entry_reference as collector
    import paired_entry_boundaries as boundaries
    import coherent_entry_snapshot as coherent
    import static_held_entry as static
    import importlib
    # The real wrapper is imported for its pinned file/config interface only;
    # its fresh method is replaced before the owner can call it.
    wrapper=Path(spec['current_wrapper']['path']);sys.path.insert(0,str(wrapper.parent))
    z=importlib.import_module(wrapper.stem)
    initial=json.loads(Path(spec['saved_fresh']['path']).read_text())
    simulation=Simulation(initial,mode);started=simulation.now
    with tempfile.TemporaryDirectory(prefix='paired-reader-software-fixture-')as tmp:
        root=Path(tmp);fresh=put(root/'initial.json',simulation.fresh())
        phase=put(root/'contract.json',dict(phase_start=started-.1,phase_deadline=started+180.,
            closed_marker=str(root/'CLOSED.json'),hardware_admission=True,hardware_scope='explicit synthetic I/O in software qualifier only',
            entry_policy=static.VERSION,admission_scope='static_reference_qualification_only',maximum_AC_calls=0,
            maximum_AB_calls=0,maximum_B_calls=0,maximum_controller_startups=0,maximum_core_transition_calls=0))
        from static_entry_profile import prepare
        profile=prepare(output=root/'profile.json',fresh=fresh,execution_contract=phase)
        prep=prepare_entry(output=root/'entry',profile_ref=profile,current_wrapper=spec['current_wrapper'],current_binding=spec['current_binding'],
            execution_contract=phase,owner_bundle=spec['owner_bundle'],runtime_build=spec['runtime_build'],base_environment=spec['base_environment'],workspace=spec['workspace'],hardware_admission=True)
        preparation=json.loads(Path(prep['path']).read_text());environment=json.loads(Path(preparation['environment']['path']).read_text())
        fake_ros=types.ModuleType('rclpy');fake_qos=types.ModuleType('rclpy.qos')
        fake_ros.init=lambda:setattr(simulation,'init_count',simulation.init_count+1)
        fake_ros.shutdown=lambda:setattr(simulation,'shutdown_count',simulation.shutdown_count+1)
        fake_ros.create_node=simulation.create_node;fake_ros.spin_once=simulation.spin
        fake_qos.QoSProfile=lambda **kwargs:kwargs
        fake_qos.ReliabilityPolicy=types.SimpleNamespace(BEST_EFFORT=0,RELIABLE=1)
        fake_qos.DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1)
        dm=types.ModuleType('dm_motor_interfaces.msg');dm.MotorRequest=dm.MotorReply=Message
        bus=types.ModuleType('can_bus.msg');bus.Frame=bus.Status=Message
        convert=types.ModuleType('rosidl_runtime_py.convert');convert.message_to_ordereddict=plain
        modules={'rclpy':fake_ros,'rclpy.qos':fake_qos,'dm_motor_interfaces.msg':dm,'can_bus.msg':bus,'rosidl_runtime_py.convert':convert}
        original_call=boundaries.StaticPairedBoundaries.__call__;actual_acquire=coherent.acquire
        def call(self,boundary,fresh,directory):
            simulation.boundary=boundary
            try:return original_call(self,boundary,fresh,directory)
            finally:simulation.boundary=None
        problem=None
        with patch.dict('os.environ',environment,clear=True),patch.dict(sys.modules,modules),patch.object(z,'fresh',simulation.fresh),\
             patch.object(time,'monotonic',lambda:simulation.now),patch.object(time,'monotonic_ns',lambda:round(simulation.now*1e9)),\
             patch.object(boundaries,'acquire',lambda f,v,d:actual_acquire(f,v,d,clock=lambda:simulation.now)),\
             patch.object(boundaries.StaticPairedBoundaries,'__call__',call),\
             patch.object(socket,'socket',side_effect=AssertionError('Network forbidden in software fixture')),contextlib.redirect_stdout(io.StringIO()):
            owner.entry_configuration()  # Complete actual file/environment qualification.
            try:owner.run()
            except BaseException as error:problem=repr(error)
            capture=root/'entry/capture'
            readiness=None;binding_rejections=0
            if mode in ('both_skew','delayed_broker'):
                assert problem is None,problem
                result=json.loads((capture/'RESULT.json').read_text())
                assert result['passed'] and len(result['rows'])==32 and result['script_read_requests']==64
                assert result['script_enable_requests']==result['script_write_requests']==0
                derived=static.derive(reference(capture/'ENTRY.json'),phase)
                assert derived['paired32_verified'] and derived['read_only_qualification_only'] and not derived['hardware_admission']
                expected_boundaries=dict(before=2,after=2)if mode=='both_skew'else dict(before=1,after=1)
                assert simulation.boundary_reads==expected_boundaries
                readiness=result.get('startup_readiness')
                if mode=='delayed_broker':
                    assert readiness and 3.<=readiness['ready_at']-started<5.
                    assert result['finished']-result['started']<=20.
                if readiness and mode=='both_skew':
                    original_entry=json.loads((capture/'ENTRY.json').read_text())
                    for mutation in ('missing_readiness','late_ready','missing_TX','missing_channel'):
                        changed=copy.deepcopy(result)
                        if mutation=='missing_readiness':changed.pop('startup_readiness')
                        elif mutation=='late_ready':changed['startup_readiness']['ready_at']=changed['finished']+1
                        elif mutation=='missing_TX':changed['startup_readiness']['final']['first_received'].pop('TX')
                        else:changed['startup_readiness']['final']['missing']=['receive:status']
                        bad=put(root/(mutation+'-result.json'),changed)
                        bad_entry=put(root/(mutation+'-entry.json'),dict(original_entry,result=bad))
                        try:static.derive(bad_entry,phase)
                        except ValueError as error:assert 'broker readiness'in str(error);binding_rejections+=1
                        else:raise AssertionError('Invalid startup evidence admitted')
            elif mode in ('missing_broker','silent_broker','missing_status','missing_axis','stale_raw','stale_status','bad_status','overall_timeout'):
                assert problem is not None and not(capture/'ENTRY.json').exists()
                result=json.loads((capture/'RESULT.json').read_text())
                assert not result['passed'] and result['after_error']is None
                readiness=result['startup_readiness']
                if mode=='overall_timeout':
                    assert 20.<result['finished']-result['started']<21.
                    assert 0<simulation.request_kinds.count(3)<64 and len(result['rows'])<32
                else:
                    assert not simulation.request_kinds and result['script_read_requests']==0
                    assert result['finished']-result['started']<7.01
                if mode in ('missing_broker','silent_broker','missing_status','missing_axis'):
                    assert readiness['ready_at']is None and readiness['final']['missing']
                else:
                    assert readiness['ready_at']is not None
                    assert 'publisher:' not in str(readiness['final']['missing'])
                assert simulation.boundary_reads==dict(before=1,after=1)
            else:
                assert problem is not None and not(capture/'ENTRY.json').exists()
                if mode=='before_drift':
                    assert 'drift'in problem and simulation.nodes_created==0 and not simulation.request_kinds
                    assert simulation.boundary_reads==dict(before=1,after=0)
                else:
                    result=json.loads((capture/'RESULT.json').read_text());assert not result['passed'] and result['after_error'] and result['script_read_requests']==64
                    assert simulation.boundary_reads==dict(before=1,after=3 if mode=='after_exhaust'else 1)
            assert simulation.init_count==simulation.shutdown_count==1
            assert simulation.nodes_created==simulation.destroy_count
        return dict(case=mode,passed=True,expected_failure=problem,complete_owner_configuration=True,complete_owner_run=True,
            complete_collector=mode!='before_drift',synthetic_read_batches=simulation.request_kinds.count(3),boundary_reads=simulation.boundary_reads,
            owned_nodes_destroyed=simulation.destroy_count,ros_shutdowns=simulation.shutdown_count,temporary_capture_removed=True,
            startup_readiness=readiness,simulated_duration=simulation.now-started,binding_rejections=binding_rejections)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--spec',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--startup-readiness',action='store_true');args=parser.parse_args()
    spec=json.loads(args.spec.read_text());owner=Path(spec['owner_bundle']['path']).parent
    sys.path[:0]=[str(owner),str(Path(spec['runtime_build']['path']).parent/'active/supervisor'),str(Path(__file__).parent)]
    for key in ('owner_bundle','runtime_build','current_binding','current_wrapper','base_environment','saved_fresh'):
        assert reference(spec[key]['path'])==spec[key]
    modes=['both_skew','before_drift','after_exhaust','after_fault']
    if args.startup_readiness:modes+=['delayed_broker','missing_broker','silent_broker','missing_status','missing_axis','stale_raw','stale_status','bad_status','overall_timeout']
    checks=[run_case(spec,mode)for mode in modes]
    report=dict(passed=True,source=reference(__file__),specification=reference(args.spec),checks=checks,
        scope='Complete selected owner, actual entry configuration and collector/derivation control flow with synthetic ROS and fresh snapshots. All acquisition-like outputs deleted; no hardware evidence produced.',
        mocked_boundaries=['ROS initialization, messages, publishers and raw frame inputs','fresh snapshot I/O','monotonic clock'],network_forbidden=True,hardware_admission=False,physical_calls=0)
    args.output.open('x').write(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(passed=True,complete_flow_cases=len(checks),review=reference(args.output))))


if __name__=='__main__':main()
