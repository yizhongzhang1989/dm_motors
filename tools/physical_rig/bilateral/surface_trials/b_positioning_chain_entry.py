"""One frozen A/C pose across the two distinct retained B retreat stages."""
from pathlib import Path

from unloaded_runtime_context import read, checked


def static_contract(profile):
    provenance = profile['provenance']
    phase = read(provenance['execution_contract'])
    if 'positioning_chain' not in phase:
        return provenance['execution_contract']
    chain_ref = phase['positioning_chain']
    chain = read(chain_ref)
    stage = phase['positioning_stage']
    if (chain.get('schema') != 1 or type(stage) is not int or stage not in (0, 1)
            or chain['maximum_B_calls'] != 2 or phase['maximum_B_calls'] != 1
            or phase['phase_deadline'] != chain['phase_deadline']
            or phase['preparation_deadline'] != chain['preparation_deadline']
            or phase['closed_marker'] != chain['closed_marker']
            or phase['B_trial'] != chain['stages'][stage]['trial']
            or phase['B_physical_invocation'] != chain['stages'][stage]['physical_invocation']
            or profile['profile_id'] != chain['stages'][stage]['profile_id']
            or provenance['static_entry'] != chain['static_entry']
            or phase['static_reference_contract'] != chain['static_reference_contract']):
        raise ValueError('B stage differs from the prospective two-stage positioning chain')
    original = read(chain['static_entry'])
    reference = read(chain['static_reference_contract'])
    if (original['execution_contract'] != chain['static_reference_contract']
            or reference['admission_scope'] != 'static_reference_qualification_only'
            or original.get('read_only_qualification_only') is not True
            or original['software_fixture'] != provenance['software_fixture']):
        raise ValueError('Both B stages require the same prospective read-only A/C reference')
    if stage == 0:
        if ('predecessor_review' in provenance
                or provenance['entry_binding'] != chain['initial_binding']):
            raise ValueError('First B stage must start from the declared original core')
    else:
        prior_ref = provenance.get('predecessor_review')
        if not prior_ref or Path(prior_ref['path']) != Path(chain['stages'][0]['review_path']):
            raise ValueError('Long B retreat requires the exact short-stage audit')
        prior = read(prior_ref)
        task = read(prior['task'])
        prior_phase = read(task['execution_contract'])
        prior_profile = read(task['runtime_profile'])
        if (prior.get('passed') is not True or prior.get('normal_positioning_completed') is not True
                or prior['auditor'] != chain['stages'][0]['auditor']
                or not .022 <= prior['upper_clearance'] <= .026
                or prior['static_entry'] != chain['static_entry']
                or provenance['entry_binding'] != prior['current_binding']
                or prior_phase['positioning_chain'] != chain_ref
                or prior_phase['positioning_stage'] != 0
                or task['hardware_admission'] is not (not provenance['software_fixture'])
                or task['trial_id'] != chain['stages'][0]['trial']
                or prior_profile['provenance']['software_fixture'] != provenance['software_fixture']):
            raise ValueError('Short-stage STOP, restoration or original pose handoff is missing')
        for key in ('current_binding', 'terminal', 'restoration', 'current_fresh'):
            checked(prior[key])
    return chain['static_reference_contract']
