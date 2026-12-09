"""Private ROS fake-axis integration: causal output, expiry, reversal and restart."""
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

ROOT = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
path = ROOT/'shelf-research-node-v1/source/test/private/test_ordinary_k20_research_node.DRAFT.py'
spec = importlib.util.spec_from_file_location('master_progress_fixture', path)
fx = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fx)


def profile(**changes):
    value = fx.selected_profile(research_profile='surface_master_progress_v1',
        stiffness='500.0', local_damping='0.65', coupling_damping='0.3',
        spring_high_frequency_ratio='0.1', spring_transition_time='0.5',
        common_velocity_high_frequency_ratio='1.0', common_velocity_transition_time='0.08')
    value.update(changes)
    return value


def nominal(target):
    _, (_, velocity, _, damping, _) = fx.old.codec(target)
    return target['torque']-damping*(target['velocity']-velocity)


@pytest.mark.parametrize('sign', [1., -1.])
def test_progress_target_expiry_reversal_and_restart(tmp_path, sign):
    binary = fx.parent.private_environment(tmp_path)
    rclpy.init()
    node = Node('master_progress_replay', enable_rosout=False, start_parameter_services=False)
    class Stimulus(fx.old.Stimulus):
        begin = None
        fixed = 0.
        def __call__(self, axis, message):
            value = super().__call__(axis, message)
            q = self.fixed
            if self.begin is not None:
                t = max(0., value.receive_time-self.begin)
                q = sign*(.02*min(t,.20)-.02*max(0.,min(t-.80,.25)))
            value.position = value.native_position = value.absolute_position = q
            self.sent[(axis+1,value.feedback_count)].update(position=q,native_position=q)
            return value
    stim = Stimulus()
    trace = tmp_path/'timing.csv'
    axes = fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,feedback_transform=stim,
        overrides=profile(timing_trace_file=str(trace),timing_trace_capacity='30000'))
    trials = []
    try:
        axes.wait(lambda:axes.states and axes.state.commands_ready and axes.state.paired)
        axes.hold(.08)
        for trial in range(2):
            begin = time.monotonic()
            axes.start();axes.hold(.20)
            assert axes.state.phase==BilateralState.ACTIVE and axes.state.quality==BilateralState.NORMAL
            if trial==0:
                stim.begin=time.monotonic();axes.hold(1.16)
                assert abs(nominal(fx.old.target_values(axes.state.target_a)))>.035
            else:
                axes.hold(.15)
                assert abs(nominal(fx.old.target_values(axes.state.target_a)))<1e-10
            assert axes.state.phase==BilateralState.ACTIVE and axes.state.quality==BilateralState.NORMAL
            end=time.monotonic();trials.append((begin,end))
            assert axes.call(axes.stop_client,Trigger.Request()).success
            axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed and axes.enabled==[False,False])
            stim.begin=None;stim.fixed=-sign*.001
            axes.hold(.12)
    finally:
        fx.parent.close_private(axes,node)

    histories=({},{});inputs=[]
    for row in fx.old.read_trace(trace):
        kind=int(row['kind'])
        if kind in (1,2):
            suffix='a' if kind==1 else 'b'
            sequence=int(row['feedback_sequence_'+suffix]);sample=stim.sent[(kind,sequence)]
            stamp=float(row['feedback_time_'+suffix]);assert stamp==sample['time']
            histories[kind-1][stamp]=sample['position']
        elif int(row['phase'])==BilateralState.ACTIVE and float(row['common_time'])>=0:
            common=float(row['common_time']);qb=fx.old.at_time(histories[1],common)
            assert abs(fx.old.at_time(histories[0],common)-qb)<1e-12
            inputs.append(dict(time=common,host=float(row['host_time']),qb=qb,
                targets=[axes.by_sequence[(i+1,int(row['target_sequence_'+suffix]))]['values']
                         for i,suffix in enumerate(('a','b'))]))
    evidence=[]
    for trial,(begin,end) in enumerate(trials):
        rows=[r for r in inputs if begin<=r['host']<end];assert len(rows)>80
        anchor_t,anchor_q=rows[0]['time'],rows[0]['qb'];events=[]
        for before,current in zip(rows,rows[1:]):
            t,q=current['time'],current['qb']
            assert 0<=t-before['time']<=.020
            if t==before['time']:
                assert q==before['qb'];continue
            if t-anchor_t>.300+1e-12:anchor_t,anchor_q=t,q
            elif abs(q-anchor_q)>=.002:
                events.append((t,.06 if q>anchor_q else -.06));anchor_t,anchor_q=t,q
        steps=[]
        for i,(start,value) in enumerate(events):
            expiry=min(start+.300,events[i+1][0]) if i+1<len(events) else start+.300
            steps.extend(((start,value),(expiry,-value)))
        errors=[]
        for r in rows:
            t=r['time'];expected=sum(value*(-math.expm1(-(t-stamp)/.030)) for stamp,value in steps if t>=stamp)
            a,b=r['targets']
            for target in (a,b):
                assert target['kp']==0. and abs(target['kd']-.95)<1e-12
                assert abs(target['velocity'])<1e-12
            error=abs(nominal(a)-expected);errors.append(error)
            assert error<1e-10 and abs(nominal(b))<1e-10
        if trial==0:
            assert any(v>0 for _,v in events) and any(v<0 for _,v in events)
            quiet=[r for r in rows if stim.begin is None and begin+.95<r['host']<begin+1.0]
            assert quiet and max(abs(nominal(r['targets'][0])) for r in quiet)<.001
        else:assert not events
        evidence.append(dict(trial=trial,commands=len(rows),events=events,max_error=max(errors)))
    (tmp_path/'independent-target-replay.json').write_text(json.dumps(evidence,indent=2)+'\n')


@pytest.mark.parametrize('change', [{'stiffness':'20.0'}, {'local_damping':'0.4'},
    {'coupling_damping':'0.0'}, {'spring_high_frequency_ratio':'0.2'}])
def test_unselected_progress_settings_fail_before_attachment(tmp_path,change):
    binary=fx.parent.private_environment(tmp_path)
    rclpy.init();node=Node('master_progress_rejection',enable_rosout=False,start_parameter_services=False)
    axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,overrides=profile(**change))
    try:
        deadline=time.monotonic()+4.
        while axes.child.poll() is None and time.monotonic()<deadline:axes.pump(shutdown=True)
        assert axes.child.poll()==1
        assert not axes.requests and not axes.observed_targets and axes.enabled==[False,False]
    finally:fx.parent.close_private(axes,node)


def test_progress_selector_and_tuning_cannot_change_while_running(tmp_path):
    binary=fx.parent.private_environment(tmp_path)
    rclpy.init();node=Node('master_progress_parameters',enable_rosout=False,start_parameter_services=False)
    axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,overrides=profile())
    atom=node.create_client(SetParametersAtomically,axes.namespace+'/controller/set_parameters_atomically')
    def send(values):
        return axes.call(atom,SetParametersAtomically.Request(parameters=[Parameter(k,value=v).to_parameter_msg()for k,v in values.items()])).result
    try:
        axes.wait(lambda:axes.states and axes.state.commands_ready and axes.state.paired and atom.service_is_ready())
        axes.hold(.08)
        assert not send({'local_damping':.4}).successful
        assert not send({'research_profile':'surface_cross_velocity_v1'}).successful
        axes.start();axes.hold(.2)
        assert not send({'coupling_damping':.25}).successful
        assert axes.state.phase==BilateralState.ACTIVE and axes.enabled==[True,True]
        assert axes.call(axes.stop_client,Trigger.Request()).success
        axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed and axes.enabled==[False,False])
    finally:
        node.destroy_client(atom);fx.parent.close_private(axes,node)
