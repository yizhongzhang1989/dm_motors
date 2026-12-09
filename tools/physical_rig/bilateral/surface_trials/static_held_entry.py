"""Prospective disabled pose for explicitly selected contact experiments.

No live reads or motion. The existing paired32 acquisition must occur after
the new execution contract is declared, before positioning. A later admission
compares against this original pose, never against a newly fitted reference.
This establishes no dynamic preload branch, contact, or usability result.
"""
import math
from passive_return_entry import frozen_state, native_state, SampleSeparationError, _code
from unloaded_runtime_context import read, checked, HELD_PROFILE_ID, COMPLETE_K200_ID, COMPLETE_K200_IDS, COMPLETE_K200_CAUSAL_ID

VERSION = 'direct_held_static_entry_v1'
COMPLETE_VERSION = 'positive_complete_static_entry_v1'
POLICIES = {HELD_PROFILE_ID: VERSION, **{profile: COMPLETE_VERSION for profile in COMPLETE_K200_IDS}}
SCOPES = {VERSION: 'direct_held_release_only', COMPLETE_VERSION: 'positive_K200_complete_cycle_only'}
READER_SHA = 'ee84387b2ea5ad122aa1f4cf3c581a33509337f9afe85a968b55ca0d01e0a235'
COHERENT_READER_SHA = '51cbfa457c5a5230b11c739decb4e9b636d2f274a3159fbca0de750e2da02324'
READINESS_READER_SHA = '47f9fffe51039c10a1cd245266055ec16917514060303db4ba2a4cc84f9a9fdc'
READINESS_HELPER_SHA = 'bbf5f725c798d49fc1c9b10425ed0b7fd875229effbb4132f751284831fc4370'
VALIDATOR_SHA = '4e39731d76f969ceac4778d37ecbf405ca0658f3976c56e8b4493977e0024c27'


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def compare(current, origin):
    if current['at'] < origin['at']:
        raise ValueError('Current pose precedes the frozen entry')
    delta = {axis: current['native_codes'][axis]-origin['native_codes'][axis]
             for axis in ('1', '3')}
    if any(abs(value) > 2 for value in delta.values()) or abs(sum(delta.values())) > 2:
        raise ValueError('Frozen disabled entry pose drift exceeded two codes')
    return delta


def derive(entry_ref, contract_ref):
    """Reconstruct the original pose from a pinned, prospective paired32 read."""
    phase = read(contract_ref)
    reference_only = phase.get('admission_scope') == 'static_reference_qualification_only'
    policy = phase.get('entry_policy')
    allowed_scope = ('static_reference_qualification_only' if reference_only else SCOPES.get(policy))
    if (policy not in SCOPES or (reference_only and policy != VERSION)
            or phase.get('admission_scope') != allowed_scope
            or type(phase.get('maximum_B_calls')) is not int
            or phase['maximum_B_calls'] not in (0, 1) or phase.get('maximum_AB_calls') != (0 if reference_only else 1)
            or phase.get('maximum_AC_calls') != 0
            or not finite(phase.get('phase_start'))):
        raise ValueError('Explicit finite selected-contact static-entry contract required')
    if reference_only and any(phase.get(k)!=0 for k in ('maximum_B_calls','maximum_controller_startups','maximum_core_transition_calls')):
        raise ValueError('Reference-only qualification cannot admit motion or restart')
    entry = read(entry_ref)
    acquisition = read(entry['configuration'])
    result = read(entry['result'])
    fixture = entry.get('software_fixture')
    if type(fixture) is not bool or fixture == bool(phase.get('hardware_admission')):
        raise ValueError('Entry fixture/hardware scope differs from its contract')
    if (entry.get('read_only') is not True
            or acquisition['execution_contract'] != contract_ref
            or acquisition['current_binding'] != entry['current_binding']
            or acquisition['runtime_profile'] != entry['runtime_profile']
            or acquisition['owner_bundle'] != entry['owner_bundle']
            or acquisition.get('hardware_admission') is not (not fixture)):
        raise ValueError('Original paired entry and acquisition bindings differ')
    for key in ('current_binding', 'runtime_profile', 'owner_bundle'):
        checked(entry[key])
    bundle = read(entry['owner_bundle'])
    for item in bundle['files']:
        checked(item)
    if (result.get('passed') is not True or result.get('immutable_before_enable') is not True
            or result.get('script_enable_requests') != 0 or result.get('script_write_requests') != 0
            or result.get('script_read_requests') != 64 or len(result.get('rows', [])) != 32
            or result.get('problem') is not None or result.get('after_error') is not None
            or result['source']['sha256'] not in (READER_SHA, COHERENT_READER_SHA, READINESS_READER_SHA) or result['source'] not in bundle['files']
            or result['validator'] != acquisition['validator']
            or result['validator']['sha256'] != VALIDATOR_SHA):
        raise ValueError('Complete unchanged read-only paired32 evidence required')
    checked(result['source']); checked(result['validator'])
    if result['source']['sha256'] == READINESS_READER_SHA:
        helper=dict(path=result['source']['path'].rsplit('/',1)[0]+'/paired_reader_readiness.py',sha256=READINESS_HELPER_SHA)
        startup=result.get('startup_readiness', {})
        ready=startup.get('ready_at')
        first=startup.get('final', {}).get('first_received', {})
        requests=result.get('requests', [])
        if (helper not in bundle['files'] or not finite(ready) or not requests
                or not result['started']<=ready<=requests[0]['at']/1e9
                or any(not finite(first.get(role)) or not result['started']<=first[role]<=ready
                       for role in ('TX','RX','status'))
                or startup.get('final', {}).get('missing')!=[]):
            raise ValueError('Complete broker readiness before paired read requests required')
    if result['source']['sha256'] in (COHERENT_READER_SHA, READINESS_READER_SHA):
        from paired_entry_boundaries import verify_records
        verify_records(result, read(entry['runtime_profile']))
    elif reference_only:
        raise ValueError('Read-only qualification requires the coherent paired reader')
    if not all(finite(result.get(key)) for key in ('started', 'finished')):
        raise ValueError('Finite acquisition timestamps required')
    if not phase['phase_start'] <= result['started'] < result['finished']:
        raise ValueError('Static entry must be measured after its prospective contract')
    before = read(result['before'])
    after = frozen_state(read(result['after']))
    if not phase['phase_start'] <= before['checked_at'] <= result['started'] < after['at'] <= result['finished']:
        raise ValueError('Disabled snapshots do not bracket this acquisition')
    # These are the existing validator's raw compact-position observations,
    # not requested positions or an inferred dynamic transmission offset.
    checks = result['summary']['current_geometry_checks']
    if len(checks) != 64:
        raise ValueError('Both axes require all original paired raw observations')
    counts = {'1': 0, '3': 0}
    for row in checks:
        axis = str(row['axis'])
        if axis not in counts or abs(_code(row['native']['position'])-after['native_codes'][axis]) > 2:
            raise ValueError('Acquisition moved outside the frozen native pose')
        counts[axis] += 1
    if any(count != 32 for count in counts.values()):
        raise ValueError('Unequal paired entry populations')
    value = dict(version=policy, entry=entry_ref, execution_contract=contract_ref,
                frozen=after, software_fixture=fixture, paired32_verified=True,
                dynamic_branch_qualified=False, contact_qualified=False,
                source_compensation=False, hardware_admission=False)
    if reference_only:value['read_only_qualification_only']=True
    return value


def verify(initial, profile):
    provenance = profile.get('provenance', {})
    policy = POLICIES.get(profile.get('profile_id'))
    if (policy is None or profile.get('role') != 'active'
            or provenance.get('entry_policy') != policy):
        raise ValueError('Static entry requires its explicitly selected active contact policy')
    ref = provenance.get('static_entry')
    if not ref:
        raise ValueError('Prospective static entry reference required')
    value = read(ref)
    if value.get('version') != policy:
        raise ValueError('Static reference belongs to another contact policy')
    if value.get('read_only_qualification_only'):
        raise ValueError('Read-only qualification cannot admit a held-release task')
    try:
        rebuilt = derive(value['entry'], value['execution_contract'])
    except SampleSeparationError as problem:
        raise ValueError('Frozen reference itself is incoherent') from problem
    if value != rebuilt or provenance.get('execution_contract') != value['execution_contract']:
        raise ValueError('Static reference changed or belongs to another execution contract')
    if bool(provenance.get('software_fixture')) != value['software_fixture']:
        raise ValueError('Software entry cannot admit a physical profile')
    # A skewed sample must never hide a changed pose. Only coherence itself
    # can cause another read; drift, invalid state and provenance fail at once.
    compare(native_state(initial), value['frozen'])
    current = frozen_state(initial)
    delta = compare(current, value['frozen'])
    return dict(passed=True, static_entry=ref, current=current, difference_codes=delta,
                dynamic_branch_qualified=False, contact_qualified=False,
                source_compensation=False, hardware_admission=False)
