"""Read-only qualification of disabled startup/restoration preparation.

No ROS init, process launch, scheduling change or transition execution. The only
call to main must refuse software-only admission before entering its body.
"""
import copy
import importlib.util
import json
import os
from pathlib import Path
import struct
import sys
from unittest.mock import patch

from build_unloaded_runtime import reference
from unloaded_runtime_context import read, HELD_PROFILE_ID


def qualify(preparation_ref):
    prepared=read(preparation_ref);config=read(prepared['configuration'])
    if config['hardware_admission']is not False:raise ValueError('Only software fixtures may enter this qualifier')
    source=Path(prepared['transition_source']['path']);sys.path.insert(0,str(source.parent))
    spec=importlib.util.spec_from_file_location('offline_disabled_transition',source)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    context=module.lifecycle;checks=[]
    assert context.path('wrapper').parent==context.workspace().parent
    checks.append(dict(name='generated_wrapper_keeps_support_import_directory',passed=True))
    def rejected(name,call,reason=None):
        try:call()
        except (ValueError,RuntimeError,FileExistsError)as error:
            if reason and reason not in str(error):raise
            checks.append(dict(name=name,rejected=True,reason=str(error)))
        else:raise AssertionError('Invalid lifecycle input accepted: '+name)
    rejected('main_refuses_before_IO',module.main,'no hardware admission')
    assert not(context.path('transition')/'LIFECYCLE-INTENT.json').exists()
    bindings=read(prepared['bindings']);plan=read(prepared['plan'])
    context.check_binding(bindings,plan)
    checks.append(dict(name='current_task_source_recovery_binding',passed=True))
    # These are genuine live /proc/library/scheduling identity checks, read-only.
    module.bound_core_only()
    checks.append(dict(name='current_disabled_core_identity_and_libraries',passed=True))
    before=read(bindings['calibration'])
    geometry=module.check_geometry_binding(before['snapshot'],module.selected_geometry,
        module.recovery_geometry,module.startup_geometry,module.physical_geometry)
    assert geometry['passed'];checks.append(dict(name='role_specific_recovery_geometry',passed=True,geometry=geometry))
    gap=.2 if read(config['runtime_profile'])['profile_id']==HELD_PROFILE_ID else .024
    bad=copy.deepcopy(before['snapshot']);bad['8082']['state']['position']=-328.99126610741183-gap
    rejected('wrong_selected_entry_geometry',lambda:module.check_geometry_binding(bad,module.selected_geometry,
        module.recovery_geometry,module.startup_geometry,module.physical_geometry))
    import yaml
    for row in plan['rows']:
        original=yaml.safe_load(Path(row['old_parameters']['path']).read_text())
        candidate=yaml.safe_load(Path(row['candidate_parameters']['path']).read_text())
        module.validate_config(original,candidate,row['name'])
        bad=copy.deepcopy(candidate);next(iter(bad.values()))['ros__parameters']['control_rate']=1000.
        rejected('unselected_parameter_'+row['name'],lambda o=original,b=bad,n=row['name']:module.validate_config(o,b,n))
    checks.append(dict(name='all_selected_parameter_changes_accepted',passed=True))
    for axis in (1,2,3):
        assert module.wire_allowed(axis,bytes([255]*7+[253]),'TX')=='FD'
        assert module.wire_allowed(2047,bytes([axis,0,85,9])+struct.pack('<I',module.WD[axis]),'TX')=='unchanged_watchdog'
        for label,data in [('enable',bytes([255]*7+[252])),('target',bytes.fromhex('7fff7ff0000007ff'))]:
            rejected(label+'_'+str(axis),lambda a=axis,d=data:module.wire_allowed(a,d,'TX'),'Unexpected output')
    bad=copy.deepcopy(bindings);bad['source_pins'].append(dict(path='/software-fixture/INITIAL.json',sha256='0'*64))
    rejected('mutable_initial_dependency',lambda:context.check_binding(bad,plan),'Mutable phase bookkeeping')
    bad=copy.deepcopy(plan);bad['task_plan']=prepared['configuration']
    rejected('wrong_restoration_task',lambda:context.check_binding(bindings,bad),'normal recovery and source task differ')
    phase_end=context.configuration()['phase']['phase_deadline']
    expired_time=phase_end+100.
    assert context.deadline(expired_time)==(expired_time+180. if config['purpose']=='restoration' else phase_end)
    checks.append(dict(name='bounded_cleanup_after_phase_expiry',passed=True,purpose=config['purpose'],deadline=context.deadline(expired_time)))
    # Exercise refusal/one-attempt bookkeeping with an in-memory admission
    # fixture. Do not call main under this patch. It writes one intent only.
    allowed=copy.deepcopy(context.configuration());allowed['hardware_admission']=True;allowed['phase']['hardware_admission']=True
    with patch.object(context,'configuration',lambda:allowed),patch.object(context.time,'monotonic',lambda:expired_time):
        if config['purpose']=='startup':
            rejected('expired_startup_admission',context.admit_transition,'Closed or expired')
        else:
            context.admit_transition()
            rejected('second_cleanup_intent',context.admit_transition)
            intent=json.loads((context.path('transition')/'LIFECYCLE-INTENT.json').read_text())
            assert intent['maximum_calls']==1 and not intent['automatic_retry']
            checks.append(dict(name='cleanup_intent_is_single_use',passed=True))
    return dict(passed=True,checks=checks,preparation=preparation_ref,source=reference(__file__),
        actual_live_core_identity_checked=True,calibration_is_software_fixture=True,
        no_ros_or_motor_IO=True,no_transition_executed=True,hardware_admission=False)


if __name__=='__main__':
    print(json.dumps(qualify(reference(sys.argv[1])),allow_nan=False))
