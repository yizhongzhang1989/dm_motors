"""Private-domain integration tests only; fake motors, real research node, ROS atomic settings."""
from pathlib import Path
import importlib.util
import math
import sys
import time
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.node import Node
from rcl_interfaces.srv import SetParametersAtomically, GetParameters
from dm_motor_interfaces.msg import BilateralState
from std_srvs.srv import Trigger

ROOT=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
p=ROOT/'shelf-research-node-v1/source/test/private/test_ordinary_k20_research_node.DRAFT.py'
spec=importlib.util.spec_from_file_location('surface_original_fixture',p)
fx=importlib.util.module_from_spec(spec);spec.loader.exec_module(fx)
sys.path.insert(0,str(Path(__file__).parent))
from hf75_zero_gains import parameters


@pytest.mark.parametrize('k,B,D', [(20.,.25,0.),(30.,.5,.1),(35.,.75,.2),(50.,1.,.25),(75.,1.5,.35),(100.,.5,0.),(200.,.25,.35),(300.,1.5,0.),(500.,.5,.15),(750.,.5,.25),(999.5,1.,.1),(1000.,.5,.25)])
def test_atomic_gain_transaction_and_active_interlock(tmp_path,k,B,D):
    binary=fx.parent.private_environment(tmp_path)
    rclpy.init(); node=Node('test_surface_tuning',enable_rosout=False,start_parameter_services=False)
    initial=parameters(500.,1.,0.)
    ov=fx.selected_profile(research_profile='surface_hf75_zero_tunable_v1',**{n:str(v)for n,v in initial.items()})
    stim=fx.old.Stimulus()
    axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,feedback_transform=stim,overrides=ov)
    atom=node.create_client(SetParametersAtomically,axes.namespace+'/controller/set_parameters_atomically')
    read=node.create_client(GetParameters,axes.namespace+'/controller/get_parameters')
    def send(values):
        return axes.call(atom,SetParametersAtomically.Request(parameters=[Parameter(n,value=v).to_parameter_msg()for n,v in values.items()])).result
    def readback():
        keys=list(initial)
        vals=axes.call(read,GetParameters.Request(names=keys)).values
        return dict(zip(keys,[v.double_value for v in vals]))
    try:
        axes.wait(lambda:axes.states and axes.state.commands_ready and axes.state.paired and atom.service_is_ready() and read.service_is_ready());axes.hold(.08)
        assert not send({'local_damping':0.1,'stiffness':20.}).successful
        assert readback()==initial
        assert not send({'stiffness':1000.}).successful  # stale ratio/tau for new K
        cfg=parameters(k,B,D);rr=send(cfg);assert rr.successful,rr.reason
        assert readback()==cfg
        axes.start();axes.hold(.2);assert axes.state.phase==BilateralState.ACTIVE and axes.state.quality==BilateralState.NORMAL
        for target in (axes.state.target_a,axes.state.target_b):
            assert target.kp==0. and abs(target.kd-(B+2*D))<1e-12
        assert not send({'local_damping':.375}).successful
        assert readback()==cfg
        # Both endpoints remain active and current target gains persist after rejection.
        axes.hold(.03);assert axes.state.phase==BilateralState.ACTIVE and axes.enabled==[True,True]
        assert axes.call(axes.stop_client,Trigger.Request()).success
        axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed and axes.enabled==[False,False])
        assert send(initial).successful and readback()==initial
    finally:
        node.destroy_client(atom);node.destroy_client(read);fx.parent.close_private(axes,node)


def configuration(k=1000., **changes):
    values=fx.selected_profile(research_profile='surface_hf75_zero_tunable_v1',
        **{n:str(v)for n,v in parameters(k,.5,.25).items()})
    values.update(changes)
    return values


@pytest.mark.parametrize('changes', [
    {'stiffness':'19.0'}, {'stiffness':'1001.0'},
    {'local_damping':'0.2499'}, {'local_damping':'1.5001'},
    {'coupling_damping':'-0.0001'}, {'coupling_damping':'0.3501'},
    {'spring_high_frequency_ratio':'0.05'}, {'spring_transition_time':'1.0'},
])
def test_invalid_range_never_attaches_motors(tmp_path,changes):
    binary=fx.parent.private_environment(tmp_path)
    rclpy.init();node=Node('range_startup_reject',enable_rosout=False,start_parameter_services=False)
    axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,overrides=configuration(**changes))
    try:
        deadline=time.monotonic()+4
        while axes.child.poll() is None and time.monotonic()<deadline:axes.pump(shutdown=True)
        assert axes.child.poll()==1
        deadline=time.monotonic()+.1
        while time.monotonic()<deadline:axes.pump(shutdown=True)
        assert not axes.requests and not axes.observed_targets and not axes.full_targets
        assert axes.enabled==[False,False]
    finally:fx.parent.close_private(axes,node)


@pytest.mark.parametrize('k',[20.,500.,1000.])
def test_first_half_bin_is_zero_and_restart_reseeds(tmp_path,k):
    binary=fx.parent.private_environment(tmp_path)
    rclpy.init();node=Node('range_zero_start',enable_rosout=False,start_parameter_services=False)
    stimulus=fx.old.Stimulus();holder=[]
    def feedback(axis,message):
        stimulus.position=-25./65535./2 if holder and all(holder[0].enabled) else 0.
        return stimulus(axis,message)
    axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,
        feedback_transform=feedback,overrides=configuration(k));holder.append(axes)
    try:
        axes.wait(lambda:axes.states and axes.state.commands_ready and axes.state.paired);axes.hold(.08)
        for restart in range(2):
            before=time.monotonic();axes.start();axes.hold(.08)
            for axis in (1,2):
                rows=[r for (a,seq),r in axes.by_sequence.items()
                      if a==axis and r['time']>=before and r['values']['kd']==1.]
                assert rows
                target=rows[0]['values'];_,(_,vd,_,kd,_)=fx.old.codec(target)
                assert abs(target['torque']-kd*(target['velocity']-vd))<1e-10
            assert axes.state.phase==BilateralState.ACTIVE
            assert axes.call(axes.stop_client,Trigger.Request()).success
            axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed
                      and axes.enabled==[False,False]);axes.hold(.10)
    finally:fx.parent.close_private(axes,node)


@pytest.mark.parametrize('k',[20.,500.,1000.])
def test_step_response_and_native_guard(tmp_path,k):
    binary=fx.parent.private_environment(tmp_path)
    rclpy.init();node=Node('range_step_guard',enable_rosout=False,start_parameter_services=False)
    stimulus=fx.old.Stimulus()
    axes=fx.old.ObservedAxes(node,tmp_path/'axes',binary,kd_limit=5.,
        feedback_transform=stimulus,overrides=configuration(k))
    try:
        axes.wait(lambda:axes.states and axes.state.commands_ready and axes.state.paired);axes.hold(.08)
        axes.start();axes.hold(.2);stimulus.position=.001;start=time.monotonic();axes.hold(.4)
        cfg=parameters(k,.5,.25);high=k*cfg['spring_high_frequency_ratio'];tau=cfg['spring_transition_time']
        pairs=[(at-start,abs(fx.nominal_component(v.target_a)))for at,v in axes.states
               if start+.01<at<start+.39 and v.phase==BilateralState.ACTIVE]
        for lo,hi in[(.03,.10),(.25,.36)]:
            points=[(dt,force)for dt,force in pairs if lo<dt<hi];assert points
            for dt,force in points:
                expected=.64*math.tanh(.001*(high+(k-high)*(1-math.exp(-dt/tau)))/.64)
                assert abs(force-expected)<.016,(k,dt,force,expected)
        stimulus.mode='trip'
        axes.wait(lambda:axes.state.phase==BilateralState.IDLE and axes.state.stop_confirmed,timeout=4.)
        assert axes.enabled==[False,False]
        assert any('prepublication_native_estimate axis=2'in v.message for _,v in axes.states)
    finally:fx.parent.close_private(axes,node)
