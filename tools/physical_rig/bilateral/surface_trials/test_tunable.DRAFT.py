"""Private-domain integration tests only; fake motors, real research node, ROS atomic settings."""
from pathlib import Path
import importlib.util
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
sys.path.insert(0,'/home/robot/Documents/dm_motors/tools/physical_rig/bilateral/surface_trials')
from gains import parameters


@pytest.mark.parametrize('k,B,D', [(20.,.25,0.),(500.,.5,.15),(1000.,1.5,.35)])
def test_atomic_gain_transaction_and_active_interlock(tmp_path,k,B,D):
    binary=fx.parent.private_environment(tmp_path)
    rclpy.init(); node=Node('test_surface_tuning',enable_rosout=False,start_parameter_services=False)
    initial=parameters(500.,1.,0.)
    ov=fx.selected_profile(research_profile='surface_tunable_v1',**{n:str(v)for n,v in initial.items()})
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
