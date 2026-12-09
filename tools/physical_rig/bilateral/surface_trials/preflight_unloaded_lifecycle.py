"""Run the actual transition's complete read-only prefix before admission.

The selected prefix ends before calibration output, ROS imports or process
operations. Only the admission intent and self-qualification receipt checks
are omitted here; the unchanged executable checks both at actual invocation.
"""
import ast
import importlib.util
import json
from pathlib import Path
import sys
import time

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked


def inspect(preparation_ref, *, allow_software_fixture=False, after_stop=False):
    prepared=read(preparation_ref);config=read(prepared['configuration'])
    calibration=read(read(prepared['bindings'])['calibration'])
    fixture=config['hardware_admission']is False or calibration.get('software_fixture')is True
    if fixture and not allow_software_fixture:raise ValueError('Software fixture cannot prepare actual hardware recovery')
    source=Path(prepared['transition_source']['path']);checked(prepared['transition_source'])
    sys.path.insert(0,str(source.parent))
    spec=importlib.util.spec_from_file_location('unloaded_actual_preflight',source)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    main=next(n for n in ast.parse(source.read_text()).body if isinstance(n,ast.FunctionDef)and n.name=='main')
    keep=[];omitted=[];reached=False
    for statement in main.body:
        expression=ast.unparse(statement)
        if expression=='bound_core_only()':reached=True;break
        if expression=='lifecycle.admit_transition()' or expression=="contract = m.read(O / 'EXECUTION-CHECKS001.json')" or (
                isinstance(statement,ast.Assert)and expression.startswith("assert contract['passed']")):
            omitted.append(expression);continue
        keep.append(statement)
    if not reached or len(omitted)!=3:raise ValueError('Unrecognized pre-IO boundary')
    if not any(isinstance(n,ast.Call)and isinstance(n.func,ast.Name)and n.func.id=='check_geometry_binding'
               for statement in keep for n in ast.walk(statement)):
        raise ValueError('Complete geometry binding missing from preflight')
    if any(isinstance(n,ast.Import)and any(a.name=='rclpy'for a in n.names)for statement in keep for n in ast.walk(statement)):
        raise ValueError('Preflight reached ROS initialization boundary')
    main.name='preparation_prefix';main.body=keep
    tree=ast.fix_missing_locations(ast.Module(body=[main],type_ignores=[]))
    exec(compile(tree,str(source),'exec'),module.__dict__)
    module.preparation_prefix();module.bound_core_only()
    if after_stop and config['purpose']!='restoration':
        raise ValueError('Only post-STOP restoration may inspect a latched core')
    current=None if after_stop else module.z.fresh()
    phase=read(config['execution_contract'])
    eligible=not fixture and not after_stop and phase.get('hardware_admission')is True
    if eligible:
        for port in ('8081','8082','8088'):
            before=calibration['snapshot'][port]['state'];now=current['snapshot'][port]['state']
            if (abs(now['position']-before['position'])>2*25/65535
                    or abs(now['native_position']-before['native_position'])>2*25/65535
                    or now['phase']!=0 or now['status']!=0 or now['target_active'] or now['active_source']):
                raise ValueError('Actual disabled preparation anchor changed')
        if config['purpose']=='startup' and (time.monotonic()>=phase['phase_deadline']or Path(phase['closed_marker']).exists()):
            raise ValueError('Expired/closed startup cannot be prepared for execution')
    return dict(passed=True,at=time.monotonic(),preparation=preparation_ref,source=reference(__file__),
        transition=prepared['transition_source'],configuration=prepared['configuration'],statements=len(keep),
        omitted_self_receipt_and_intent_only=omitted,current_identity_checked=True,
        fresh_ready_state_checked=not after_stop,post_stop_frozen_geometry=after_stop,
        calibration_is_software_fixture=fixture,hardware_preparation_eligible=eligible,
        current=current,no_hardware_IO=True,no_transition_executed=True)


def seal(preparation_ref,review_ref):
    prepared=read(preparation_ref);review=read(review_ref);config=read(prepared['configuration'])
    if (review.get('passed')is not True or review['preparation']!=preparation_ref
            or review['transition']!=prepared['transition_source']or review['configuration']!=prepared['configuration']):
        raise ValueError('Exact successful preparation preflight required')
    eligible=(config['hardware_admission']is True and review['hardware_preparation_eligible']is True
              and review['calibration_is_software_fixture']is False)
    checks=dict(passed=eligible,software_preparation_passed=True,hardware_admission=eligible,
        transition_source=prepared['transition_source'],tests=review_ref,bindings=prepared['bindings'],plan=prepared['plan'])
    return put(Path(config['paths']['transition'])/'EXECUTION-CHECKS001.json',checks)


if __name__=='__main__':
    prepared=reference(sys.argv[1]);report=inspect(prepared)
    output=Path(read(prepared)['output'])
    review=put(output/'PREIO-REVIEW.json',report)
    print(json.dumps(dict(review=review,checks=seal(prepared,review)),allow_nan=False))
