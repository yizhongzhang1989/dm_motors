"""No-motion ready entry: audited B825, then AB924 no-parent abort/restore."""
from pathlib import Path
import sys
Q=Path(__file__).resolve().parent
sys.path.insert(0,str(Q/'adapters'))
from workflow_common import ref,read,checked,module
UPPER=-328.99126610741183


def ready(policy_reference,state,fresh):
    if policy_reference!=ref(Q/'INITIAL-RESUME-POLICY.json'):
        raise ValueError('Exact B825/AB924 no-motion continuity policy required')
    p=read(policy_reference)
    for value in p.values():
        if isinstance(value,dict)and set(value)=={'path','sha256'}:checked(value)
    a=read(p['positioning_review']);task=read(a['task']);phase=read(task['execution_contract'])
    entry=read(Q/'POSITIONING-PACKAGES-v2.json')['entries']['positive_free200']
    if (not a['passed']or not a['normal_positioning_completed']or task['trial_id']!='B825'
            or not task['hardware_admission']or phase['B_physical_invocation']!=789
            or phase['positioning_key']!='positive_free200' or not .195<=a['upper_clearance']<=.205
            or a['auditor']!=ref(Path(entry['bindings'])/'audit_b_positioning.py')
            or read(task['runtime_profile'])['source_component']!=read(entry['build'])['source_component']):
        raise ValueError('Actual original free200 positioning audit required')
    for v in [a[k]for k in ('terminal','restoration','current_fresh','current_binding','static_entry')]+a['evidence']:checked(v)
    start=read(p['startup_config']);restore=read(p['restoration_config']);abort=read(p['abort_result'])
    term=read(p['abort_terminal']);idle=read(p['idle_result']);run=read(p['restoration_run']);core=read(p['required_initial_binding'])
    if (start['current_binding']!=a['current_binding']or restore['current_binding']!=p['startup_completed']
            or start['runtime_profile']!=restore['runtime_profile']or term['current_binding']!=p['startup_completed']
            or term['result']!=p['abort_result']or not term['preparation_aborted']
            or not all(abort[k]for k in ('passed','no_parent_intent','no_parent_spawn','no_new_motion'))
            or not all(idle[k]for k in ('passed','no_start','no_enable'))
            or run['returncode']!=0 or not run['child_exit_confirmed']or run['timeout']
            or ref(Path(restore['paths']['binding'])/'COMPLETED.json')!=p['required_initial_binding']
            or core['receipt']!=ref(restore['paths']['receipt'])
            or not all(core[k]for k in ('completed','no_enable_requested','native_reference_restored','B_reference_preserved'))
            or not read(p['closed_phase'])['closed']or not read(p['verification'])['passed']):
        raise ValueError('Exact no-parent abort/ordinary-restoration continuity required')
    if state['current_binding']!=p['required_initial_binding']or state['physical_parent_invocations']!=790:
        raise ValueError('Current binding or counted ordinal no longer matches ready pose')
    for port in ('8081','8082','8088'):
        v=fresh['snapshot'][port];s=v['state']
        if not(v['connected']and s['ready']and s['feedback_fresh']and s['absolute_position_valid']
                and s['phase']==s['status']==0 and not s['active_source']and not s['target_active']):
            raise ValueError('Fresh source-free disabled axes required')
    b=fresh['snapshot']['8082']['state'];gap=UPPER-b['position']
    if not .195<=gap<=.205:raise ValueError('Original ready gap195..205mrad required')
    # Preserve the actual B825 group A/C reference, not a historical B807 pose.
    sys.path[:0]=[entry['bindings'],entry['tooling']]
    helper=module('ready_original_static',Path(entry['tooling'])/'static_held_entry.py')
    static=read(a['static_entry'])
    if static['software_fixture']is not False or static!=helper.derive(static['entry'],static['execution_contract']):
        raise ValueError('Actual paired32 B825 static derivation required')
    delta=helper.compare(helper.native_state(fresh),static['frozen'])
    return dict(passed=True,current_binding=state['current_binding'],upper_clearance=gap,
        positioning_review=p['positioning_review'],abort_terminal=p['abort_terminal'],original_static=a['static_entry'],
        actual_native_code_delta=delta,initial_B_calls=0,next_main_fresh_static_and_geometry_required=True)


def admit(*args,**kwargs):raise ValueError('Only prospective no-motion ready route admitted')
def compare_original(*args,**kwargs):raise ValueError('No historical initial continuation admitted')
