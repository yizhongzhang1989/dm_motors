"""Bind the frozen package to a new, explicit hardware phase; no process launch."""
from pathlib import Path
import sys,time
Q=Path(__file__).resolve().parent;sys.path[:0]=[str(Q),str(Q/'adapters')]
from workflow_common import read,ref,put,checked
from sequence_budget import LIMITS,ROUTE_LIMITS
from sequence_spec import load,match_state
SPEC=load(Q)

def prepare(output,phase_plan,state):
 p=read(phase_plan);root=Path(phase_plan['path']).parent;output=Path(output)
 if (root!=Q or output!=root/'SEQUENCE.json'
     or p.get('sequence_spec')!=ref(Q/'SEQUENCE-SPEC.json')
     or any(p[k]!=SPEC[k] for k in ('phase_start','phase_deadline','preparation_deadline'))
     or p['maximum_physical_calls']!=LIMITS['physical'] or p['maximum_seconds']!=5400 or p['maximum_preparation_seconds']!=3600
     or p['phase_deadline']!=p['phase_start']+5400 or p['preparation_deadline']!=p['phase_start']+3600
     or read(Q/'PREPARATION-READY.json')['execution_package']!=ref(Q/'EXECUTION-PACKAGE.json')
     or time.monotonic()>=p['preparation_deadline']):raise ValueError('Exact new hardware phase and original finite clock required')
 if (state['active_phase']!=str(root)or not state['work_in_progress']or state['physical_parent_invocations']!=SPEC['initial_physical_invocations']
     or state['physical_motion_invocations']!=SPEC['initial_physical_invocations'] or state['candidate_physical_attempts']!=SPEC['initial_candidate_attempts']
     or not state['all_axes_disabled']or not state['normal_restoration_complete']or not state['current_ordinary_core_restored']):raise ValueError('Unchanged stopped entry and exact counts required')
 match_state(SPEC,state)
 package=read(read(Q/'PREPARATION-READY.json')['execution_package'])
 if not package['passed']or not package['execution_ready']:raise ValueError('Qualified execution package required')
 for item in package['files']:checked(item)
 s=dict(objective=p['objective'],phase_directory=str(root),phase_start=p['phase_start'],phase_deadline=p['phase_deadline'],deadline=p['phase_deadline'],preparation_deadline=p['preparation_deadline'],cleanup_reserve_seconds=1800,closed_marker=str(root/'CLOSED.json'),maximum_seconds=5400,maximum_preparation_seconds=3600,hardware_admission=True,software_fixture=False,automatic_retry=False,stop_on_first_failure=True,execution_package=ref(Q/'EXECUTION-PACKAGE.json'),sequence_driver=ref(Q/'remaining_driver.py'),sequence_launcher=ref(Q/'launch_remaining.py'),case_driver=ref(Q/'workflow_driver.py'),positioning_driver=ref(Q/'positioning_group.py'),budget_owner=ref(Q/'sequence_budget.py'),resource_caps=LIMITS,route_caps=ROUTE_LIMITS,maximum_physical_calls=LIMITS['physical'],maximum_B_calls=LIMITS['B'],maximum_AB_calls=1,maximum_AC_calls=0,maximum_core_transitions=LIMITS['core'],maximum_controller_startups=1,maximum_total_paired32_readers=LIMITS['paired32'],maximum_private_parent_calls=0,maximum_binary_builds=0,maximum_controller_candidates=0,maximum_source_candidates=0,maximum_scoring_candidates=0,first_B_trial=SPEC['first_B_trial'],prospective_main_trials=[SPEC['request']['trial']],sequence_spec=ref(Q/'SEQUENCE-SPEC.json'),initial_physical_invocations=SPEC['initial_physical_invocations'],initial_binding=state['current_binding'],initial_wrapper=state['current_wrapper'],initial_environment=state['current_environment'],initial_preparation=state['current_preparation'],initial_hardware=state['current_hardware'],initial_candidate_attempts=SPEC['initial_candidate_attempts'],initial_same_issue_attempts=state['same_issue_physical_attempts'],initial_private_calls=state['private_parent_invocations'],execution_adapter=ref(Q/'EXECUTION-ADAPTER-MANIFEST.json'),work_metric=ref(Q/'work_sequence_metrics.py'),measurement=ref(Q/'WORK-SEQUENCE-MEASUREMENT-POLICY.json'),sequence_requests=ref(Q/'REMAINING-REQUESTS-v2.json'),family_packages=ref(Q/'REMAINING-FAMILIES-v2.json'),work_design=ref(Q/'REMAINING-WORKFLOW-DESIGN.json'),work_requirement_s=None,initial_case=1,coding_after_start=False,full_sequence_credit=False,full_usability_qualified=False,goal_complete=False)
 return put(output,s)
