"""Exercise the declared settings on the actual node with private scripted axes.

This checks settings, startup, branch output and STOP wiring. Feedback is not a
physical model, and this program cannot grant mechanical or hardware admission.
"""
from pathlib import Path
import hashlib
import json
import math
import os
import statistics
import sys
import time
import traceback
from extra_damping_range_settings import FIXED, K_VALUES, DAMPING, settings, describe

source, binary, directory = map(Path, sys.argv[1:4])
assert os.environ.get('ROS_DOMAIN_ID') == '209', 'Private domain209 required'
directory.mkdir()
sys.path.insert(0, str(source/'test'))
from bilateral_fixture import FakeAxes, configure_test_environment
configure_test_environment(directory)
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParametersAtomically, GetParameters
from std_srvs.srv import Trigger
from dm_motor_interfaces.msg import BilateralState

rclpy.init()
node = Node('full_range_settings_private', enable_rosout=False, start_parameter_services=False)
axes = None
clients, checks, captures = [], [], []
positions = [0., 0.]
velocities = [0., 0.]
failure = None
started = time.monotonic()


def feedback(axis, message):
    message.position = message.native_position = message.absolute_position = positions[axis]
    # Native vcode2047 decodes to -50/4095; the selected controller's
    # half-bin centering then gives zero. A synthetic exact0 would produce a
    # nonzero centered input and a30ms startup filter transient.
    message.velocity = velocities[axis]-50/4095
    return message


try:
    overrides = dict(config_file='/home/robot/Documents/dm_motors/config/bilateral_physical_rig.yaml',
        control_mode='differential_torque', coupling_mode='bilateral', direction='1',
        known_free_lower_surface='-1.0', known_free_upper_surface='1.0',
        friction_compensation_enabled='false', friction_compensation_fraction='0.0',
        extra_viscous_a='0.0', extra_viscous_b='0.0', extra_viscous_velocity_limit='0.0',
        nearest_feedforward='false', spring_parallel_maxwell_stiffness='0.0',
        spring_parallel_maxwell_transition_time='0.02', common_velocity_high_frequency_ratio='1.0',
        common_velocity_transition_time='0.08', feedback_age='0.02', feedback_stop='0.04',
        pair_skew='0.005', target_validity='0.03', recovery_time='0.1')
    overrides['net_unloading_memory_enabled']='true'
    overrides['known_free_leader_velocity_enabled']='true'
    overrides.update({k: str(v).lower() if type(v) is bool else str(v)
                      for k, v in {**FIXED, **settings(20.)}.items()})
    axes = FakeAxes(node, directory/'fixture', str(binary), overrides=overrides,
                    feedback_transform=feedback, kd_limit=5.)
    atomic = node.create_client(SetParametersAtomically, axes.namespace+'/controller/set_parameters_atomically')
    get = node.create_client(GetParameters, axes.namespace+'/controller/get_parameters')
    clients = [atomic, get]
    axes.wait(lambda: axes.states and axes.state.paired and axes.state.commands_ready
              and atomic.service_is_ready() and get.service_is_ready())
    axes.hold(.08)

    def readback(names):
        request = GetParameters.Request(); request.names = list(names)
        result = axes.call(get, request)
        def value(p):
            if p.type == ParameterType.PARAMETER_BOOL: return p.bool_value
            if p.type == ParameterType.PARAMETER_STRING: return p.string_value
            assert p.type == ParameterType.PARAMETER_DOUBLE
            return p.double_value
        return dict(zip(names, map(value, result.values)))

    assert readback(['net_unloading_memory_enabled']) == {'net_unloading_memory_enabled':True}
    assert readback(['known_free_leader_velocity_enabled']) == {'known_free_leader_velocity_enabled':True}
    assert readback(FIXED) == FIXED
    checks.append(dict(fixed_parameters=readback(FIXED)))

    def select(k, damping):
        desired = settings(k, damping)
        request = SetParametersAtomically.Request()
        request.parameters = [Parameter(name=n, value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=v)) for n, v in desired.items()]
        result = axes.call(atomic, request).result
        assert result.successful, (desired, result.reason)
        assert readback(desired) == desired
        checks.append(dict(parameters=desired, accepted=True, readback=readback(desired)))

    # All27 prospective combinations are read back on the actual executable.
    for k in K_VALUES:
        for damping in DAMPING:
            select(k, damping)

    readonly=SetParametersAtomically.Request()
    readonly.parameters=[Parameter(name='net_unloading_memory_enabled',value=ParameterValue(type=ParameterType.PARAMETER_BOOL,bool_value=False))]
    rejected=axes.call(atomic,readonly).result
    assert not rejected.successful and readback(['net_unloading_memory_enabled'])['net_unloading_memory_enabled']
    checks.append(dict(readonly_selector_rejected=True,reason=rejected.reason))

    readonly.parameters[0].name='known_free_leader_velocity_enabled'
    rejected=axes.call(atomic,readonly).result
    assert not rejected.successful and readback(['known_free_leader_velocity_enabled'])['known_free_leader_velocity_enabled']
    checks.append(dict(readonly_leader_selector_rejected=True,reason=rejected.reason))

    # Invalid parameter transactions must leave the prior valid setting intact.
    prior=readback(settings(1000.,'coupling_high'))
    for key,value in [('stiffness',19.999),('stiffness',1000.001),('local_damping',.249999),('local_damping',1.500001),('coupling_damping',-.000001),('coupling_damping',.350001)]:
        request=SetParametersAtomically.Request()
        request.parameters=[Parameter(name=key,value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,double_value=value))]
        rejected=axes.call(atomic,request).result
        assert not rejected.successful,(key,value)
        assert readback(prior)==prior
        checks.append(dict(rejected_parameter=key,value=value,reason=rejected.reason,prior_setting_preserved=True))

    # Representative ends/middle, three damping choices and both contacts/free.
    # Each case has its own disabled origin, startup, small scripted error and STOP.
    for k in (20., 200., 1000.):
        for damping in DAMPING:
            for branch, b, sign in (('negative_contact', -.99, -1), ('free', 0., 1),
                                    ('positive_contact', .99, 1)):
                assert time.monotonic()-started < 90., 'Fixed90s private ceiling'
                # Bound Python evidence scans to this independent lifecycle.
                axes.full_targets.clear()
                positions[:] = [0., b]
                axes.hold(.08)
                select(k, damping)
                axes.start()
                active = time.monotonic()
                axes.hold(.18)
                before = [(a, v) for t, a, v in axes.full_targets if t > active+.11]
                changed = time.monotonic()
                positions[0] += sign*25/65535
                axes.hold(.25)
                assert axes.state.phase == BilateralState.ACTIVE and not axes.state.output_inhibited, axes.describe()
                after = [(a, v) for t, a, v in axes.full_targets if t > changed+.12]
                expected = describe(k, damping)['native_kd_requested_AB']
                assert before and after
                assert all(v.mode == 1 and v.kp == 0. and abs(v.kd-expected[a]) < 1e-12
                           and all(math.isfinite(getattr(v, n)) for n in ('position','velocity','torque'))
                           for a, v in before+after), (k,damping,branch,[(a,v.mode,v.kp,v.kd)for a,v in before+after if v.mode!=1 or v.kp!=0. or abs(v.kd-expected[a])>=1e-12],axes.describe())
                assert 'native_D_A='+format(expected[0],'.6f')+' native_D_B='+format(expected[1],'.6f') in axes.state.message
                values = {}
                for axis in (0, 1):
                    pre = [v.torque for a, v in before if a == axis]
                    post = [v.torque for a, v in after if a == axis]
                    assert len(pre) >= 10 and len(post) >= 10, (axis, len(pre), len(post))
                    values[str(axis+1)] = dict(before_median=statistics.median(pre),
                        after_median=statistics.median(post), samples=len(post),
                        delta=statistics.median(post)-statistics.median(pre))
                if branch == 'free':
                    assert abs(values['1']['delta']) < 1e-9, values
                    assert sign*values['2']['delta'] > .001, values
                else:
                    assert sign*values['1']['delta'] < -.001 and sign*values['2']['delta'] > .001, values
                assert 'net_unloading_memory=1' in axes.state.message
                unloading=None
                if k==200. and damping=='coupling_high' and branch!='free':
                    positions[0]+=sign*3*25/65535
                    axes.hold(.7)
                    loaded=time.monotonic()
                    high=[v.torque for t,a,v in axes.full_targets if a==0 and t>loaded-.1]
                    positions[0]-=sign*4*25/65535
                    axes.hold(.4)
                    low=[v.torque for t,a,v in axes.full_targets if a==0 and t>loaded+.3]
                    assert len(high)>=10 and len(low)>=10
                    assert abs(statistics.median(low))<abs(statistics.median(high))
                    assert axes.state.phase==BilateralState.ACTIVE and 'net_unloading_memory=1' in axes.state.message
                    unloading=dict(held_torque=statistics.median(high),after_unloading_torque=statistics.median(low),active=True,scope='scripted4bin return; no mechanical qualification')
                stopped = axes.call(axes.stop_client, Trigger.Request())
                assert stopped.success
                axes.wait(lambda: axes.state.stop_confirmed)
                captures.append(dict(stiffness=k, damping=damping, branch=branch, position_B=b,
                    scripted_A_error=sign*25/65535, expected_native_kd=expected,
                    output=values, unloading=unloading, net_selector_visible=True, stop_confirmed=True))
    # Direct request-level velocity validation on actual executable, both faces
    # and the transition band. Native damping and original STOP still checked.
    for branch,b,weight in [('free',0.,0.),('positive_contact',.99,1.),('negative_contact',-.99,1.),('positive_blend',.965,.5),('negative_blend',-.965,.5)]:
        axes.full_targets.clear()
        positions[:]=[0.,b];velocities[:]=[0.,0.]
        axes.hold(.08);select(1000.,'coupling_high');axes.start();axes.hold(.18)
        velocities[:]=[.1,-.1];changed=time.monotonic();axes.hold(.65)
        assert axes.state.phase==BilateralState.ACTIVE and not axes.state.output_inhibited,axes.describe()
        expected=(1-weight)*.1
        observed=[v for t,a,v in axes.full_targets if a==1 and t>changed+.55]
        assert len(observed)>=10
        assert max(abs(v.velocity-expected)for v in observed)<1e-8,(branch,expected,[v.velocity for v in observed])
        kd=describe(1000.,'coupling_high')['native_kd_requested_AB'][1]
        assert all(v.kp==0. and abs(v.kd-kd)<1e-12 for v in observed)
        stopped=axes.call(axes.stop_client,Trigger.Request());assert stopped.success
        axes.wait(lambda: axes.state.stop_confirmed)
        captures.append(dict(branch=branch,leader_velocity_request=expected,samples=len(observed),native_kd=kd,stop_confirmed=True))
        velocities[:]=[0.,0.]
except BaseException:
    failure = traceback.format_exc()
finally:
    if axes is not None:
        axes.close()
        child = dict(pid=axes.child.pid, returncode=axes.child.returncode,
                     exited=not Path('/proc', str(axes.child.pid)).exists())
    else:
        child = None
    for client in clients: node.destroy_client(client)
    node.destroy_node(); rclpy.shutdown()
    ref = lambda p: dict(path=str(p), sha256=hashlib.sha256(Path(p).read_bytes()).hexdigest())
    result = dict(passed=failure is None, failure=failure, checks=checks, cases=captures, child=child,
        binary=ref(binary), script=ref(__file__), settings_source=ref(Path(__file__).with_name('extra_damping_range_settings.py')),
        domain=209, elapsed_s=time.monotonic()-started, hardware_admission=False,
        physical_qualification=False, scope='Net-enabled actual node, readonly rejection and both-face K200 four-bin unloading; scripted feedback: atomic27validsettings,6invalidtransactions and27representative lifecycle/branch cases; no CAN, physical dynamics, achieved stiffness, lightness or release qualification')
    with (directory/'RESULT.json').open('x') as out: json.dump(result, out, indent=2); out.write('\n')
if failure: raise RuntimeError(failure)
print(json.dumps(dict(passed=True, parameter_reads=len(checks)-1, branch_cases=len(captures), child=child)))
