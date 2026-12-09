"""Actual ROS candidate with scripted axes in a private loopback domain.

No CAN broker, motor driver or physical plant is launched. This verifies atomic
settings, selected outputs and lifecycle wiring, not physical performance.
"""
from pathlib import Path
import hashlib
import json
import os
import sys
import time
import traceback

source, binary, directory = map(Path, sys.argv[1:4])
directory.mkdir()
sys.path.insert(0, str(source / 'test'))
from bilateral_fixture import FakeAxes, configure_test_environment
configure_test_environment(directory)
assert os.environ['ROS_DOMAIN_ID'] == '209'
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParametersAtomically, GetParameters
from dm_motor_interfaces.msg import BilateralState
from std_srvs.srv import Trigger

PROFILE = 'surface_known_free_tunable_v1'
KVALUES = (20., 50., 75., 100., 200., 300., 500., 750., 1000.)
NAMES = ('stiffness', 'local_damping', 'coupling_damping', 'spring_high_frequency_ratio', 'spring_transition_time')
def high(k):
    return k if k<=35 else 35. if k<=100 else 35.+(k-100)/10 if k<=200 else 45.+(k-200)/60 if k<=500 else 50.
def selected(k,b=.5,d=.25):
    return dict(zip(NAMES,(k,b,d,high(k)/k,.5+max(0.,k-500.)/500)))

rclpy.init()
node=Node('known_free_tunable_private',enable_rosout=False,start_parameter_services=False)
axes=None;clients=[];checks=[];failure=None;positions=[0.,0.];velocities=[0.,0.]
def feedback(axis,msg):
    msg.position=msg.native_position=msg.absolute_position=positions[axis]
    msg.velocity=velocities[axis]
    return msg
try:
    overrides=dict(config_file='/home/robot/Documents/dm_motors/config/bilateral_physical_rig.yaml',
        research_profile=PROFILE,control_mode='differential_torque',coupling_mode='bilateral',direction='1',
        known_free_follower_enabled='true',known_free_lower_surface='-1.0',known_free_upper_surface='1.0',
        friction_compensation_enabled='false',friction_compensation_fraction='0.0',
        extra_viscous_a='0.0',extra_viscous_b='0.0',extra_viscous_velocity_limit='0.0',
        nearest_feedforward='false',spring_parallel_maxwell_stiffness='0.0',spring_parallel_maxwell_transition_time='0.02',
        common_velocity_high_frequency_ratio='1.0',common_velocity_transition_time='0.08',
        feedback_age='0.02',feedback_stop='0.04',pair_skew='0.005',target_validity='0.03',recovery_time='0.1')
    overrides.update({k:str(v) for k,v in selected(20.).items()})
    axes=FakeAxes(node,directory/'fixture',str(binary),overrides=overrides,feedback_transform=feedback,kd_limit=5.)
    atomic=node.create_client(SetParametersAtomically,axes.namespace+'/controller/set_parameters_atomically')
    get=node.create_client(GetParameters,axes.namespace+'/controller/get_parameters');clients=[atomic,get]
    axes.wait(lambda: axes.states and axes.state.paired and axes.state.commands_ready and atomic.service_is_ready() and get.service_is_ready())
    axes.hold(.08)
    def values():
        req=GetParameters.Request();req.names=list(NAMES)
        result=axes.call(get,req);return dict(zip(NAMES,(p.double_value for p in result.values)))
    def set_values(data,expected=True):
        before=values();req=SetParametersAtomically.Request()
        req.parameters=[Parameter(name=k,value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,double_value=float(v))) for k,v in data.items()]
        response=axes.call(atomic,req).result
        assert response.successful==expected,(data,response.reason)
        after=values()
        assert after==({**before,**data} if expected else before),(before,after,data)
        checks.append(dict(request=data,accepted=response.successful,reason=response.reason,readback=after))

    for k in KVALUES:set_values(selected(k))
    for b,d in ((.25,.25),(.5,.15),(1.,.25),(.25,0.),(1.5,.35)):set_values(selected(20.,b,d))
    for data in ({'stiffness':1000.01},{'stiffness':19.},{'local_damping':.249},
                 {'coupling_damping':.351},{'stiffness':200.},
                 {'stiffness':1000.,'spring_high_frequency_ratio':.05,'spring_transition_time':.5}):
        set_values(data,False)
    set_values(selected(20.))
    axes.start()
    active_at=time.monotonic()
    axes.hold(.12)
    assert axes.state.phase==BilateralState.ACTIVE and 'known_free_tunable_NOPI_v1' in axes.state.message
    set_values({'local_damping':.25},False)
    for _ in range(30):
        positions[0]+=.0001;positions[1]+=.00007;velocities[:]=[.05,.035]
        axes.hold(.002)
    axes.hold(.1)
    assert axes.state.phase==BilateralState.ACTIVE and not axes.state.output_inhibited,axes.describe()
    stable=[v for t,_,v in axes.full_targets if t>active_at+.11]
    assert stable and all(v.kp==0 and abs(v.kd-.8)<1e-12 for v in stable)
    response=axes.call(axes.stop_client,Trigger.Request());assert response.success
    axes.wait(lambda: axes.state.stop_confirmed)
    velocities[:]=[0.,0.];axes.hold(.08)
    set_values(selected(20.,.25,.25))
    axes.start();active_at=time.monotonic();axes.hold(.18)
    later=[v for t,_,v in axes.full_targets if t>active_at+.11]
    assert later and all(abs(v.kd-.55)<1e-12 for v in later)
    response=axes.call(axes.stop_client,Trigger.Request());assert response.success
    axes.wait(lambda: axes.state.stop_confirmed)
    checks.append(dict(active_updates_rejected=True,restarted_native_D=.55,baseline_native_D=.8,targets=len(axes.full_targets)))
except BaseException as exc:
    failure=traceback.format_exc()
finally:
    if axes is not None:
        axes.close()
        child=dict(pid=axes.child.pid,returncode=axes.child.returncode,exited=not Path('/proc',str(axes.child.pid)).exists())
    else:child=None
    for client in clients:node.destroy_client(client)
    node.destroy_node();rclpy.shutdown()
    result=dict(passed=failure is None,failure=failure,checks=checks,child=child,domain=209,
        binary=dict(path=str(binary),sha256=hashlib.sha256(binary.read_bytes()).hexdigest()),
        source=dict(path=__file__,sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),
        scope='Actual node/ROS callback and target wiring against scripted messages; no CAN, plant or hardware qualification',hardware_admission=False)
    (directory/'RESULT.json').write_text(json.dumps(result,indent=2)+'\n')
if failure:raise RuntimeError(failure)
print(json.dumps(dict(passed=True,checks=len(checks),child=child)))
