"""A disabled paired-read specification with no executable motion plan."""
import math
from unloaded_runtime_context import read

PROFILE_ID = 'disabled_static_pose_read_only_v1'
BIN = 25 / 65535


def validate(profile, phase):
    from static_held_entry import VERSION, SCOPES
    if (profile.get('schema') != 1 or profile.get('profile_id') != PROFILE_ID
            or profile.get('role') != 'active' or profile.get('hardware_admission') is not False
            or 'plan' in profile or 'parameter_reference' in profile
            or type(profile.get('anchor')) is not int or not 0 <= profile['anchor'] < 65535):
        raise ValueError('Disabled read-only profile cannot contain a motion plan or controller parameters')
    provenance = profile.get('provenance', {})
    policy = phase.get('entry_policy')
    reference_only = phase.get('admission_scope') == 'static_reference_qualification_only'
    allowed_scope = 'static_reference_qualification_only' if reference_only else SCOPES.get(policy)
    if (provenance.get('read_only') is not True or provenance.get('no_motion_permitted') is not True
            or policy not in SCOPES or (reference_only and policy != VERSION)
            or phase.get('admission_scope') != allowed_scope
            or phase.get('maximum_AC_calls') != 0):
        raise ValueError('Explicit static read-only scope required')
    if phase['admission_scope']=='static_reference_qualification_only' and any(
            phase.get(key)!=0 for key in ('maximum_B_calls','maximum_AB_calls','maximum_controller_startups','maximum_core_transition_calls')):
        raise ValueError('Static reference qualification cannot admit motion or a core transition')
    initial = read(provenance['fresh'])
    native = initial['snapshot']['8088']['state']['native_position']
    if not math.isfinite(native) or abs(native - (profile['anchor'] * BIN - 12.5)) > BIN:
        raise ValueError('Static source anchor differs from original disabled observation')
    if initial['checked_at'] < phase['phase_start']:
        raise ValueError('Static read specification must follow the prospective contract')
    return initial


def prepare(*, output, fresh, execution_contract):
    """File-only preparation; all live disabled/raw guards run in the reader."""
    from prepare_unloaded_profile import put
    initial = read(fresh)
    native = initial['snapshot']['8088']['state']['native_position']
    if not math.isfinite(native):
        raise ValueError('Finite disabled C anchor required')
    profile = dict(schema=1, profile_id=PROFILE_ID, role='active',
        anchor=round((native + 12.5) / BIN), hardware_admission=False,
        provenance=dict(fresh=fresh, execution_contract=execution_contract,
            read_only=True, no_motion_permitted=True, software_fixture=False))
    validate(profile, read(execution_contract))
    return put(output, profile)
