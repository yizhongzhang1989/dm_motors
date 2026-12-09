#!/usr/bin/env python3
"""Prepare one current finite operating request without moving hardware.

All task numbers, counters, routes and reservations are immutable task data.
Copied execution programs stay byte-identical between preparations. Preparation
does not register a session or grant permission to start a controller.
"""
import argparse
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import time

from current_operating_request import STATUS, checked, read, reference, prepare as parameters


def put(path, value):
    with Path(path).open('x') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')
    return reference(path)


def fresh(state):
    """The existing bound observer checks actual disabled state and identities."""
    checked(state['current_binding'])
    checked(state['current_wrapper'])
    code = """import importlib.util,json,sys
from pathlib import Path
p=Path(sys.argv[1]);sys.path.insert(0,str(p.parent))
s=importlib.util.spec_from_file_location('current_prepare_observer',p)
m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
assert m.D==json.loads(Path(sys.argv[2]).read_text())
print(json.dumps(m.fresh(),allow_nan=False))
"""
    result = subprocess.run(
        ['/usr/bin/python3', '-B', '-c', code, state['current_wrapper']['path'],
         state['current_binding']['path']], env=read(state['current_environment']),
        capture_output=True, text=True, timeout=30, check=True)
    return json.loads(result.stdout)


def prepare(*, state_path, catalog_reference, output, mode, stiffness,
            local_damping, coupling_damping, phase_start=None):
    before = reference(state_path)
    state = read(before)
    catalog = read(catalog_reference)
    if (catalog['kind'] != 'current_sequence_preparation_template_v1'
            or catalog['entry'] != reference(__file__)
            or catalog['controller'] != state['current_controller_candidate']
            or catalog['hardware_admission'] is not False):
        raise ValueError('Current exact preparation template required')
    if mode not in ('contact-negative', 'contact-positive', 'loaded-positive'):
        raise ValueError('Select a retained contact or held finite source')
    if not all(state[k] is True for k in
               ('all_axes_disabled', 'normal_restoration_complete', 'current_ordinary_core_restored')):
        raise ValueError('Disabled restored ordinary state required')
    entries = catalog['template_files']
    relative_paths = [item['relative'] for item in entries]
    if len(set(relative_paths)) != len(relative_paths):
        raise ValueError('Duplicate template destination')
    for item in entries:
        relative = Path(item['relative'])
        if relative.is_absolute() or '..' in relative.parts:
            raise ValueError('Template path must remain inside output')
        checked(item['file'])
    output = Path(output).resolve()
    workspace = Path(catalog['workspace'])
    if (not workspace.is_absolute() or workspace.resolve() != workspace
            or output.parent != workspace
            or Path(state['current_wrapper']['path']).parent != workspace.parent):
        raise ValueError('Preparation must be a new direct child of the bound rig workspace')
    output.mkdir()  # Never reuse a previous preparation, including a failure.
    for item in entries:
        target = output / item['relative']
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(item['file']['path'], target)
    entry_status = put(output / 'ENTRY-STATUS.json', state)
    try:
        observed = fresh(state)
        put(output / 'INITIAL-FRESH.json', observed)
        axis = observed['snapshot']['8082']['state']
        route_run = subprocess.run(
            ['/usr/bin/python3', '-B', str(output / 'route_probe.py')],
            input=json.dumps(dict(mode=mode, absolute=axis['position'], native=axis['native_position'])),
            capture_output=True, text=True, timeout=30, check=True)
        routes = json.loads(route_run.stdout)
        route_review = put(output / 'ROUTE-PREPARATION.json', dict(
            measured=reference(output / 'INITIAL-FRESH.json'), predictions=routes,
            nominal_only=True, live_admission_required=True, physical_calls=0))
        trial = 'AB' + str(state['next_AB_trial'])
        (output / 'requests').mkdir()
        request_result = parameters(state_path=state_path, mode=mode,
            output=output / 'requests' / trial, task_id=trial, stiffness=stiffness,
            local_damping=local_damping, coupling_damping=coupling_damping)
        values = read(request_result['parameters'])
        put(output / 'REQUEST-PREPARATION.json', request_result)
        family = {'contact-negative': 'negative', 'contact-positive': 'positive',
                  'loaded-positive': 'direct_held'}[mode]
        families = read(reference(output / 'REMAINING-FAMILIES-v2.json'))['families']
        selected = families[family]
        if selected['controller'] != catalog['controller']:
            raise ValueError('Prepared family selected another controller')
        duration_audit = read(catalog['duration_contract_audit'])
        durations = [item for item in duration_audit['families'] if item['family'] == family]
        if (duration_audit['audit_complete'] is not True or len(durations) != 1
                or durations[0]['runtime'] != selected['selected_runtime']):
            raise ValueError('Duration audit must bind the selected actual runtime')
        duration = durations[0]
        checked(duration['actual_contract'])
        runtime_files = read(selected['selected_runtime'])['files']
        if duration['actual_contract'] not in runtime_files:
            raise ValueError('Actual duration contract is not pinned by the selected runtime')
        if family == 'direct_held' and request_result['parameters']['sha256'] not in {
                row['parameters']['sha256'] for row in selected['fixed_settings']}:
            raise ValueError('Held source requires an existing qualified fixed parameter map')
        row = dict(index=1, trial=trial, mode=mode, family=family,
                   settings={k:values[k] for k in ('stiffness', 'local_damping', 'coupling_damping')},
                   parameters=request_result['parameters'], operating_parameters=request_result['operating_parameters'])
        module_spec = importlib.util.spec_from_file_location('prepared_sequence_spec', output / 'sequence_spec.py')
        policy = importlib.util.module_from_spec(module_spec)
        module_spec.loader.exec_module(policy)
        counts = {route['group']:len(route['steps']) for route in routes}
        caps = dict.fromkeys(policy.ROUTE_NAMES, 0)
        for group, count in counts.items():
            caps[policy.GROUP_CATEGORY.get(group, group)] += count
        b = sum(counts.values())
        limits = dict(physical=b+1, B=b, AB=1, AC=0, core=b+2,
                      controller=1, paired32=2*(b+1), private=0, binary=0)
        start = time.monotonic() if phase_start is None else phase_start
        if not time.monotonic()-3600 < start <= time.monotonic():
            raise ValueError('An unexpired preparation clock is required')
        spec = dict(schema=1, kind='current_finite_sequence_spec_v1', request=row,
                    routes=list(counts), route_counts=counts, resource_caps=limits, route_caps=caps,
                    first_B_trial=state['next_B_trial'], next_AB_trial=state['next_AB_trial'],
                    initial_physical_invocations=state['physical_parent_invocations'],
                    initial_candidate_attempts=state['candidate_physical_attempts'],
                    controller=catalog['controller'], phase_start=start, phase_deadline=start+5400,
                    preparation_deadline=start+3600, automatic_retry=False, hardware_admission=False,
                    initial_entry_status=entry_status, preparation_catalog=catalog_reference,
                    source_duration_s=duration['actual_contract_values']['C_DURATION'],
                    active_duration_s=duration['actual_contract_values']['ACTIVE_MAX'],
                    duration_contract=duration['actual_contract'],
                    exposed_duration_qualified=False, full_usability_qualified=False)
        for key in ('binding', 'wrapper', 'environment', 'preparation', 'hardware'):
            spec['initial_'+key] = state['current_'+key]
        policy.match_state(spec, state)
        spec_ref = put(output / 'SEQUENCE-SPEC.json', spec)
        design = put(output / 'REMAINING-WORKFLOW-DESIGN.json', dict(
            cases=[{k:row[k] for k in ('index', 'trial', 'family', 'settings')}],
            routes=[list(counts)], route_counts=counts, sequence_spec=spec_ref))
        put(output / 'REMAINING-REQUESTS-v2.json', dict(requests=[row],
            family_packages=reference(output / 'REMAINING-FAMILIES-v2.json'), work_requirement=design))
        plan = dict(objective='One current finite '+mode+' operating request',
                    phase_start=start, phase_deadline=start+5400, preparation_deadline=start+3600,
                    maximum_seconds=5400, maximum_preparation_seconds=3600, cleanup_reserve_seconds=1800,
                    maximum_physical_calls=b+1, maximum_B_calls=b, maximum_AB_calls=1,
                    maximum_AC_calls=0, maximum_core_transitions=b+2,
                    maximum_controller_startups=1, maximum_total_paired32_readers=2*(b+1),
                    maximum_binary_builds=0, controller=catalog['controller'],
                    controller_replay=selected['controller_replay'],
                    positive_source_binary=families['positive']['producer'],
                    source_binary=families['negative']['producer'],
                    sequence_spec=spec_ref, automatic_retry=False, hardware_admission=False)
        for key in ('binding', 'wrapper', 'environment', 'preparation', 'hardware'):
            plan['current_'+key] = state['current_'+key]
        for name in ('PLAN.json', 'CANDIDATE-PLAN.json', 'EFFECTIVE-PLAN.json'):
            put(output / name, plan)
        put(output / 'EXECUTION-ADAPTER-MANIFEST.json', dict(
            family_packages=reference(output / 'REMAINING-FAMILIES-v2.json'),
            sequence_requests=reference(output / 'REMAINING-REQUESTS-v2.json'),
            files=[reference(p) for p in sorted((output / 'adapters').glob('*.py'))], hardware_admission=False))
        if reference(state_path) != before:
            raise ValueError('Current status changed during preparation')
        return put(output / 'PREPARED-OPERATION.json', dict(
            passed=True, preparation_only=True, at=time.monotonic(), catalog=catalog_reference,
            sequence_spec=spec_ref, route_review=route_review, prepared_from_state=before,
            programs_unchanged=[dict(relative=item['relative'], sha256=reference(output/item['relative'])['sha256'])
                                for item in entries], physical_calls=0, hardware_admission=False,
            session_registered=False, execution_package_pending=True, goal_complete=False))
    except BaseException as error:
        put(output / 'PREPARATION-FAILURE.json', dict(at=time.monotonic(), error=repr(error),
            hardware_admission=False, physical_calls=0, automatic_retry=False))
        raise


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state', type=Path, default=STATUS)
    parser.add_argument('--catalog', type=Path, required=True)
    parser.add_argument('--catalog-sha256', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mode', choices=('contact-negative', 'contact-positive', 'loaded-positive'), required=True)
    parser.add_argument('--stiffness', type=float, required=True)
    parser.add_argument('--local-damping', type=float, required=True)
    parser.add_argument('--coupling-damping', type=float, required=True)
    args = parser.parse_args()
    print(json.dumps(prepare(state_path=args.state,
        catalog_reference=dict(path=str(args.catalog.resolve()), sha256=args.catalog_sha256),
        output=args.output, mode=args.mode, stiffness=args.stiffness,
        local_damping=args.local_damping, coupling_damping=args.coupling_damping)))
