"""Private fake-axis integration and independent reset/accepted-input replay."""
import csv
import importlib.util
import json
import math
import time
from pathlib import Path
import pytest
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from dm_motor_interfaces.msg import BilateralState
from std_srvs.srv import Trigger

ROOT=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
p=ROOT/'shelf-research-node-v1/source/test/private/test_ordinary_k20_research_node.DRAFT.py'
spec=importlib.util.spec_from_file_location('bin_position_fixture',p);fx=importlib.util.module_from_spec(spec);spec.loader.exec_module(fx)
BIN=25/65535.


def profile(**changes):
    values=fx.selected_profile(research_profile='surface_bin_position_v3',stiffness='500.0',
        local_damping='0.65',coupling_damping='0.3',spring_high_frequency_ratio='0.1',
        spring_transition_time='0.5',common_velocity_high_frequency_ratio='1.0',common_velocity_transition_time='0.08')
    values.update(changes);return values


def nominal(target):
    _,(_,v,_,d,_)=fx.old.codec(target)
    return target['torque']-d*(target['velocity']-v)


@pytest.mark.parametrize('sign',[1.,-1.])
def test_bin_position_actual_inputs_targets_and_restart(tmp_path,sign):
    binary=fx.parent.private_environment(tmp_path);rclpy.init()
    node=Node('bin_position_replay',enable_rosout=False,start_parameter_services=False)
    class Stimulus(fx.old.Stimulus):
        begin=None
        fixed=0.
        def __call__(self,axis,message):
            value=super().__call__(axis,message);q=self.fixed;v=0.
            if self.begin is not None:
                t=max(0.,value.receive_time-self.begin)
                q=sign*(.02*min(t,.25)-.02*max(0.,min(t-.6,.25)))
                v=sign*(.02 if t<.25 else -.02 if .6<t<.85 else 0.)
                offset=sign*BIN*(min(t/.1,1.)-2*max(0.,min((t-.55)/.1,1.)))
                offset_v=sign*BIN*(10. if t<.1 else -20. if .55<t<.65 else 0.)
                if axis==1:q-=offset;v-=offset_v
            q=BIN*math.floor(q/BIN)
            v=-50.+math.floor((v+50.)*4095./100.)*100./4095.
            value.position=value.native_position=value.absolute_position=q;value.velocity=v
            self.sent[(axis+1,value.feedback_count)].update(position=q,native_position=q,velocity=v)
            return value
    stim=Stimulus();trace=tmp_path/'timing.csv'
    axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,feedback_transform=stim,
        overrides=profile(timing_trace_file=str(trace),timing_trace_capacity='60000'))
    trials=[]
    try:
        axes.wait(lambda:axes.states and axes.state.commands_ready and axes.state.paired);axes.hold(.08)
        for trial in range(2):
            begin=time.monotonic();axes.start();axes.hold(.15)
            assert axes.state.phase==BilateralState.ACTIVE and axes.state.quality==BilateralState.NORMAL
            origins=[axes.state.origin_a,axes.state.origin_b]
            if trial==0:stim.begin=time.monotonic();axes.hold(1.05)
            else:axes.hold(.25)
            assert axes.state.phase==BilateralState.ACTIVE and axes.state.quality==BilateralState.NORMAL
            end=time.monotonic();trials.append((begin,end,origins))
            assert axes.call(axes.stop_client,Trigger.Request()).success
            axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed and axes.enabled==[False,False])
            stim.begin=None;stim.fixed=-sign*.001;axes.hold(.12)
    finally:fx.parent.close_private(axes,node)

    (tmp_path/'replay-inputs.json').write_text(json.dumps(dict(trials=trials,
        sent=[dict(axis=k[0],sequence=k[1],sample=v)for k,v in stim.sent.items()],
        targets=[dict(axis=k[0],sequence=k[1],sample=v)for k,v in axes.by_sequence.items()]),indent=2)+'\n')
    bp=trace.with_name(trace.name+'.bin-position.csv');lines=bp.read_text().splitlines()
    assert lines[-1].startswith('# rows=') and ' dropped=0 'in lines[-1]
    rows=list(csv.DictReader(lines[:-1]));assert len(rows)>100
    histories={};reset_host={0:0.};states={};max_projection=0.
    for row in rows:
        epoch=int(row['epoch']);axis=int(row['axis']);host=float(row['host_time']);stamp=float(row['time'])
        if row['event']=='0':
            reset_host[epoch]=host;continue
        assert row['event']=='1' and axis in(1,2)
        sample=stim.sent[axis,int(row['sequence'])]
        assert stamp==sample['time'] and float(row['position'])==sample['position']
        assert epoch>0 and int(row['phase'])in(BilateralState.ENABLING,BilateralState.ACTIVE)
        u=sample['velocity']+50/4095.;assert abs(float(row['velocity'])-u)<1e-12
        key=epoch,axis;q=sample['position'];old=states.get(key)
        if old is None:expected=q
        else:
            dt=stamp-old[0];assert 0<dt<=.020+1e-12
            expected=min(q+BIN/2,max(q-BIN/2,old[1]+dt*u))
        observed=float(row['estimated']);err=abs(observed-expected);max_projection=max(max_projection,err);assert err<1e-10
        states[key]=(stamp,expected)
        histories.setdefault(key,[]).append(dict(time=stamp,host=host,position=observed,velocity=u,sequence=int(row['sequence'])))
    dispatch=[r for r in fx.old.read_trace(trace)if int(r['kind'])==3 and int(r['phase'])==BilateralState.ACTIVE and float(r['common_time'])>=0]
    evidence=[]
    for trial,(begin,end,origins)in enumerate(trials):
        selected=[r for r in dispatch if begin<=float(r['host_time'])<end];assert len(selected)>60
        previous_time=None;old_error=memory=shaped=0.;filters=[0.,0.];filter_times=[None,None];max_force=max_velocity=0.;epochs=set()
        for row in selected:
            control=float(row['control_time']);common=float(row['common_time'])
            epoch=max((e for e,h in reset_host.items()if h<=control),key=lambda e:reset_host[e]);epochs.add(epoch)
            assert epoch>0
            positions=[]
            for i,axis in enumerate((1,2)):
                history=[v for v in histories[epoch,axis]if v['host']<=control]
                assert history
                # Both common-time brackets must already have reached this node.
                timed={v['time']:v['position']for v in history};positions.append(fx.old.at_time(timed,common))
                latest=history[-1];stamp=latest['time'];u=latest['velocity']
                suffix='a'if axis==1 else'b'
                assert latest['sequence']==int(row['feedback_sequence_'+suffix])
                if filter_times[i]is None:filter_times[i]=stamp
                elif stamp>filter_times[i]:
                    decay=math.exp(-(stamp-filter_times[i])/.008);filters[i]=decay*filters[i]+(1-decay)*u;filter_times[i]=stamp
            error=(positions[0]-origins[0])-(positions[1]-origins[1])
            if previous_time is None:previous_time=common
            elif common>previous_time:
                dt=common-previous_time;a=dt/(2*.5);memory=((1-a)*memory+a*(error+old_error))/(1+a)
                shaped=.1*error+.9*memory;old_error=error;previous_time=common
            else:assert common==previous_time
            force=.64*math.tanh(-500*shaped/.64)
            for i,suffix in enumerate(('a','b')):
                target=axes.by_sequence[(i+1,int(row['target_sequence_'+suffix]))]['values']
                assert target['kp']==0 and abs(target['kd']-.95)<1e-12
                verr=abs(target['velocity']-.3/(.65+.3)*filters[1-i]);max_velocity=max(max_velocity,verr);assert verr<1e-10
                ferr=abs(nominal(target)-force*(1 if i==0 else -1));max_force=max(max_force,ferr);assert ferr<1e-9
            if trial==1:assert abs(force)<1e-10
        assert len(epochs)==1
        evidence.append(dict(trial=trial,targets=2*len(selected),epochs=list(epochs),force_max_error=max_force,velocity_max_error=max_velocity))
    assert evidence[0]['epochs']!=evidence[1]['epochs']
    (tmp_path/'independent-bin-target-replay.json').write_text(json.dumps(dict(projection_max_error=max_projection,trials=evidence),indent=2)+'\n')


def test_bin_position_original_full_native_gate_stops(tmp_path):
    binary=fx.parent.private_environment(tmp_path);rclpy.init();node=Node('bin_native_gate',enable_rosout=False,start_parameter_services=False)
    stim=fx.old.Stimulus();axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,feedback_transform=stim,overrides=profile())
    try:
        axes.wait(lambda:axes.states and axes.state.commands_ready and axes.state.paired);axes.hold(.08);axes.start();axes.hold(.2)
        stim.mode='trip';axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed,timeout=4.)
        assert axes.enabled==[False,False] and stim.trip_sequence is not None
        assert any('prepublication_native_estimate axis=2'in state.message for _,state in axes.states)
        count=len(axes.by_sequence);axes.hold(.08);assert len(axes.by_sequence)==count
    finally:fx.parent.close_private(axes,node)


@pytest.mark.parametrize('change',[{'stiffness':'20.0'},{'local_damping':'0.4'},{'coupling_damping':'0.0'},{'spring_high_frequency_ratio':'0.2'}])
def test_bin_unselected_settings_fail_before_attachment(tmp_path,change):
    binary=fx.parent.private_environment(tmp_path);rclpy.init();node=Node('bin_profile_reject',enable_rosout=False,start_parameter_services=False)
    axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,overrides=profile(**change))
    try:
        deadline=time.monotonic()+4.
        while axes.child.poll()is None and time.monotonic()<deadline:axes.pump(shutdown=True)
        assert axes.child.poll()==1 and not axes.requests and not axes.observed_targets and axes.enabled==[False,False]
    finally:fx.parent.close_private(axes,node)


def test_bin_selector_and_gains_cannot_change_while_running(tmp_path):
    binary=fx.parent.private_environment(tmp_path);rclpy.init();node=Node('bin_parameters',enable_rosout=False,start_parameter_services=False)
    axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,overrides=profile())
    atom=node.create_client(SetParametersAtomically,axes.namespace+'/controller/set_parameters_atomically')
    def send(values):return axes.call(atom,SetParametersAtomically.Request(parameters=[Parameter(k,value=v).to_parameter_msg()for k,v in values.items()])).result
    try:
        axes.wait(lambda:axes.states and axes.state.commands_ready and axes.state.paired and atom.service_is_ready());axes.hold(.08)
        assert not send({'local_damping':.4}).successful
        assert not send({'research_profile':'surface_cross_velocity_v1'}).successful
        axes.start();axes.hold(.2);assert not send({'coupling_damping':.25}).successful
        assert axes.state.phase==BilateralState.ACTIVE and axes.enabled==[True,True]
        assert axes.call(axes.stop_client,Trigger.Request()).success
        axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed and axes.enabled==[False,False])
    finally:node.destroy_client(atom);fx.parent.close_private(axes,node)


@pytest.mark.parametrize('gap_axis',[0,1])
def test_disabled_feedback_gap_does_not_poison_start_or_restart(tmp_path,gap_axis):
    binary=fx.parent.private_environment(tmp_path);rclpy.init()
    node=Node('bin_idle_gap',enable_rosout=False,start_parameter_services=False)
    class Stimulus(fx.old.Stimulus):
        gap=False
        def __call__(self,axis,message):
            sample=super().__call__(axis,message)
            if self.gap and axis==gap_axis:sample.receive_time-=.5
            return sample
    stim=Stimulus();trace=tmp_path/'timing.csv'
    axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,feedback_transform=stim,
        overrides=profile(timing_trace_file=str(trace),timing_trace_capacity='60000'))
    try:
        axes.wait(lambda:axes.states and axes.state.commands_ready and axes.state.paired)
        for trial in range(2):
            stim.gap=True;axes.hold(.15);stim.gap=False;axes.hold(.15)
            assert axes.state.phase==BilateralState.IDLE and axes.state.paired
            axes.start();axes.hold(.15)
            assert axes.state.phase==BilateralState.ACTIVE and axes.state.quality==BilateralState.NORMAL
            assert axes.call(axes.stop_client,Trigger.Request()).success
            axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed and axes.enabled==[False,False])
    finally:fx.parent.close_private(axes,node)
    rows=list(csv.DictReader(x for x in trace.with_name(trace.name+'.bin-position.csv').open()if not x.startswith('#')))
    assert rows and all(int(x['epoch'])>0 and int(x['phase'])in(BilateralState.ENABLING,BilateralState.ACTIVE)for x in rows if x['event']=='1')


def test_active_feedback_gap_stops_and_fresh_feedback_recovers_for_restart(tmp_path):
    binary=fx.parent.private_environment(tmp_path);rclpy.init()
    node=Node('bin_active_gap',enable_rosout=False,start_parameter_services=False)
    class Stimulus(fx.old.Stimulus):
        gap=False
        def __call__(self,axis,message):
            sample=super().__call__(axis,message)
            if self.gap and axis==1:sample.receive_time-=.5
            return sample
    stim=Stimulus();axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,feedback_transform=stim,overrides=profile())
    try:
        axes.wait(lambda:axes.states and axes.state.commands_ready and axes.state.paired);axes.hold(.08)
        axes.start();axes.hold(.15);stim.gap=True;axes.hold(.05);stim.gap=False
        axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed and axes.enabled==[False,False])
        count=len(axes.by_sequence);axes.hold(.1);assert len(axes.by_sequence)==count
        axes.start();axes.hold(.15);assert axes.state.phase==BilateralState.ACTIVE and axes.state.quality==BilateralState.NORMAL
        assert axes.call(axes.stop_client,Trigger.Request()).success
        axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed and axes.enabled==[False,False])
    finally:fx.parent.close_private(axes,node)
