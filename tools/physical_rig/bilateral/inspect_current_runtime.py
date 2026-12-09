#!/usr/bin/env python3
"""Inspect the restored physical rig using its pinned read-only observer.

No controller launch, motor request, STOP or restoration is performed. This
reports the running configuration; research performance remains a separate
qualification. The latest status must point to a complete restoration receipt.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time


def reference(path):
    p=Path(path).resolve()
    return {'path':str(p),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()}


def checked_ref(item):
    if reference(item['path'])!=item:
        raise ValueError('File reference changed: '+item['path'])
    return Path(item['path'])


def read_ref(item):
    return json.loads(checked_ref(item).read_text())


def reported_progress(state):
    acceptance = state.get('current_acceptance_review')
    if acceptance:
        review = read_ref(acceptance)
        if (not review['audit_complete']
                or review['controller'] != state['current_controller_candidate']):
            raise ValueError('Acceptance summary does not match the current research controller')
        return dict(
            acceptance_review=acceptance,
            complete_workflow_cases=review['current_complete_workflow_case_count'],
            parameter_conditions=review['parameter_condition_count'],
            condition_scope=review['parameter_condition_count_scope'],
            unloaded_pairs=review['retained_free_law_evidence']['unloaded_pairs'],
            damping_comparisons=review['retained_free_law_evidence']['damping_comparisons'],
            remaining_repeats=review['current_remaining_unchanged_protocol'],
            direct_held_remaining=review['current_law_direct_held_remaining'],
            full_usability_qualified=review['full_usability_qualified'],
            scope='Binary-scoped evidence summary; no new performance scoring or motion admission.')
    return dict(complete_cycles=state['qualified_complete_cycles'],
        conditions=state['qualified_conditions'], required_conditions=state['required_conditions'],
        unloaded_pairs=state['qualified_unloaded_pairs'],
        required_unloaded_pairs=state['required_unloaded_pairs'],
        scope='Legacy snapshot counters; not a current-binary acceptance review.')


def inspect(state_path):
    state_reference=reference(state_path);state=read_ref(state_reference)
    if state.get('work_in_progress') or not state.get('normal_restoration_complete'):
        raise ValueError('Inspection requires the reported completed ordinary restoration')
    hardware=read_ref(state['current_hardware']);binding=read_ref(state['current_binding'])
    if hardware.get('passed') is not True or hardware['current_binding']!=state['current_binding'] or not binding['completed']:
        raise ValueError('Status and current hardware restoration differ')
    receipt=read_ref(hardware['normal_restoration']);command=receipt['command']
    if receipt['returncode']!=0 or not receipt['child_exit_confirmed']:
        raise ValueError('Ordinary restoration owner did not exit successfully')
    if hardware.get('restoration_kind')=='disabled_maintenance_sequence':
        preparation_ref=hardware['restoration_preparation']
        preparation=read_ref(preparation_ref)
        transition=checked_ref(preparation['transition_source'])
        if command!=['/usr/bin/python3','-B',str(transition)]:
            raise ValueError('Maintenance receipt does not bind its exact transition')
        if read_ref(preparation['configuration']).get('operation') not in {
                'disabled_current_private_prestart_abort_sequence',
                'disabled_current_private_armed_abort_sequence',
                'disabled_current_private_source_abort_sequence',
                'disabled_current_private_monitor_loss_sequence',
                'disabled_current_private_late_write_sequence'}:
            raise ValueError('Unknown disabled maintenance operation')
    else:
        preparation_ref={key:command[command.index(flag)+1] for key,flag in
            [('path','--preparation'),('sha256','--preparation-sha256')]}
    preparation=read_ref(preparation_ref);config=read_ref(preparation['configuration'])
    wrapper=hardware['current_wrapper']
    startup_rollback = hardware.get('restoration_kind') == 'disabled_startup_rollback'
    if startup_rollback:
        transition = read_ref(binding['transition'])
        audit = read_ref(binding['raw_audit'])
        if (config.get('role') != 'direct-passive-C' or config['purpose'] != 'startup'
                or binding.get('original_recovered') is not True or binding.get('candidate_installed')
                or transition.get('recovered') is not True or transition.get('success')
                or not audit['passed'] or audit['observed_enable_frames'] != 0
                or audit['observed_force_frames'] != 0
                or binding.get('ordinary_restoration_binding') != config['ordinary_binding']):
            raise ValueError('Startup rollback lacks its exact disabled recovery evidence')
        # A failed deployment can restore the ordinary core inside its startup
        # transaction. Verify that core against the frozen ordinary selection.
        ordinary = read_ref(config['ordinary_binding'])
        import yaml
        selected = [binding['broker_record'], *binding['selected_driver_records']]
        originals = [ordinary['broker_record'], *ordinary['selected_driver_records']]
        for current, original in zip(selected, originals):
            if (any(current['identity'][k] != original['identity'][k]
                    for k in ('program', 'program_sha256'))
                    or yaml.safe_load(checked_ref(current['parameters']).read_text())
                    != yaml.safe_load(checked_ref(original['parameters']).read_text())):
                raise ValueError('Recovered ordinary executable/configuration differs')
    if ((config['purpose']!='restoration' and not startup_rollback)
            or wrapper!=reference(config['paths']['wrapper'])
            or state['current_binding']!=reference(Path(config['paths']['binding'])/'COMPLETED.json')
            or binding['receipt']!=reference(config['paths']['receipt'])):
        raise ValueError('Current observer and completed restoration do not match')
    # The existing observer checks actual process identities, environment,
    # libraries, scheduling and fresh disabled states. Its import runs in the
    # exact prepared helper environment; environment values are never printed.
    environment=read_ref(preparation['environment'])
    code="""import importlib.util,json,sys
from pathlib import Path
p=Path(sys.argv[1]);sys.path.insert(0,str(p.parent))
s=importlib.util.spec_from_file_location('current_disabled_observer',p)
m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
print(json.dumps(m.fresh(),allow_nan=False))
"""
    result=subprocess.run(['/usr/bin/python3','-B','-c',code,wrapper['path']],env=environment,
                          capture_output=True,text=True,timeout=30,check=True)
    fresh=json.loads(result.stdout)
    records={r['identity']['pid']:r for r in [binding['broker_record'],*binding['selected_driver_records']]}
    processes=[]
    for identity in binding['core']:
        pid=identity['pid'];proc=Path('/proc',str(pid))
        fields=(proc/'stat').read_text().rsplit(') ',1)[1].split()
        argv=(proc/'cmdline').read_bytes().rstrip(b'\0').decode().split('\0')
        executable=reference((proc/'exe').resolve())
        if (fields[19]!=identity['start_ticks'] or fields[0]in('Z','X') or argv!=identity['args']
                or executable!={'path':identity['program'],'sha256':identity['program_sha256']}):
            raise ValueError('Actual process identity differs: '+str(pid))
        parameters=records[pid]['parameters'] if pid in records else None
        if parameters:checked_ref(parameters)
        processes.append(dict(pid=pid,start_ticks=fields[19],executable=executable,arguments=argv,
            startup_parameters=parameters,environment= binding['core_environments'][str(pid)],
            loaded_libraries=records[pid]['loaded_libraries'] if pid in records else None,
            role='ordinary_core' if pid in records else 'retained_idle_bilateral_controller'))
    if reference(state_path)!=state_reference:
        raise ValueError('Authoritative status changed during inspection')
    return dict(schema=1,passed=True,read_only=True,checked_at=time.monotonic(),status_at_read=state_reference,status_snapshot=state,
        current_binding=state['current_binding'],restoration_preparation=preparation_ref,observer=wrapper,
        processes=processes,fresh=fresh,full_usability_qualified=state['full_usability_qualified'],
        reported_progress=reported_progress(state),
        scope='Actual restored runtime inventory and disabled state. Startup parameter files do not establish live gain readbacks; progress counts are reported from status, not re-scored here.',
        motion_admission=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state',type=Path,default=Path(__file__).resolve().parents[3]/'docs/bilateral-current-status.json')
    parser.add_argument('--output',type=Path,help='Save the complete inventory to a new JSON file')
    args=parser.parse_args();report=inspect(args.state)
    if args.output:
        with args.output.open('x')as stream:json.dump(report,stream,indent=2,ensure_ascii=False,allow_nan=False);stream.write('\n')
    summary=dict(passed=True,read_only=True,processes=len(report['processes']),axes={port:{key:item['state'][key]
        for key in ('phase','status','position','target_active','active_source')}for port,item in report['fresh']['snapshot'].items()
        if port in ('8081','8082','8088')},full_usability_qualified=report['full_usability_qualified'],
        motion_admission=False,output=str(args.output)if args.output else None)
    print(json.dumps(summary,ensure_ascii=False,allow_nan=False))


if __name__=='__main__':
    main()
