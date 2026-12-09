"""Read immutable per-task inputs without rewriting qualified control logic.

Profile inputs exist before a core transition. Launch pins are bound after the
actual core and its normal recovery have been prepared. Neither file grants
permission to move; original live graph, protocol, and admission checks apply.
"""
import copy
from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path

PROFILE_ID = 'p82_d3_free_start_reverse26_v4'
BOUNDED_RETURN_ID = 'bounded_p246_to_p82_free_start_reverse26_v1'
BOUNDED_RETURN_SOURCE_SHA = '86ee34be439ce6b1cc6efe6428650f71fc1431d25048c87d6177774305c071f0'
BOUNDED_RETURN_PROGRAM_SHA = '61bff7c6a23400037dca0b1ea1149c1588c9c4bd653ae4ae85bba0e2a476bbbc'
HELD_PROFILE_ID = 'positive_p82_load60_direct_held26_v1'
HELD_SOURCE_SHA = '3f1d9d1ad87bf02010984823d53fb976949636f95b1518a1cd1debc58144356b'
HELD_GEOMETRY_SHA = 'fa97e5fadc0efcafe0c307062c675fc1f5048b0ed563f1bbce454ae4ce608524'
HELD_PARAMETERS_SHA = 'edf7444f00364c683fbbe66b6ac3adea2d1e44f29fd1d3b89f8b118adf7f7da2'
HELD_K200_PARAMETERS_SHA = 'f3330c6e72b9ca623e9bc4f59ae905638a6e5123ca0988c0093b619fe656dc02'
HELD_K1000_PARAMETERS_SHA = '8f35de56b8f1d38ec3b08b6072cb1f87d66ab6f7f87062bee822725d7f5d2d96'
COMPLETE_K200_ID = 'positive_k200_separated_p82_load60_free130_cycle26_v1'
COMPLETE_K200_SOURCE_SHA = '8a4f3f77ad12bd6749247a7ae2605400b67b67486b94ff0b5f8697608770a18c'
COMPLETE_K200_LOCAL08_PARAMETERS_SHA = 'd5931798cea491cbea549aa047a2a04115f6b097149766ee3c09b72cf1276d46'
COMPLETE_K200_PARAMETER_HASHES = frozenset((HELD_K200_PARAMETERS_SHA, COMPLETE_K200_LOCAL08_PARAMETERS_SHA))
# The historical K200 name identifies the unchanged bounded C input. Its
# prospective parameter scope is finite; other complete inputs retain their
# original K200-only restrictions. Parameter bytes and actual model binding
# are checked again by _profile before any runtime consumer can use them.
BOUNDED_CONTACT_PARAMETER_HASHES = frozenset((
    COMPLETE_K200_LOCAL08_PARAMETERS_SHA,
    HELD_PARAMETERS_SHA,
    'd0e42656b7380b323a38afdbdeba5f1efc1447ceb16f064fda8793af2e1e81d1',
    HELD_K1000_PARAMETERS_SHA,
))
COMPLETE_K200_CAUSAL_ID = 'positive_k200_causal_p82_load60_free130_cycle26_v1'
COMPLETE_K200_CAUSAL_SOURCE_SHA = 'f72056192c6eba5b2f65c2ee57e2cd60b61e0dac7d5dc245c551c0c058b856ce'
COMPLETE_K200_BOUNDED_ID = 'positive_k200_bounded_p246_to_p82_d1638_cycle26_v1'
COMPLETE_K200_BOUNDED_SOURCE_SHA = '4673033cffdd23482e7317bca0f5f2b8dbce58fa84b440e9a22dc2ab1b23ecf9'
COMPLETE_K200_BOUNDED_PROGRAM_SHA = '502d47765d5d67750b2f5ac30e55021bae03a8677e59a6199ab0945b0353b9ca'
COMPLETE_FIXED_HOLD_ID = 'positive_bounded_fixed_hold_p246_to_p82_d1638_cycle26_v1'
COMPLETE_FIXED_HOLD_SOURCE_SHA = '1281471a93bedc4f752c74ecc76ab79ea8f8937b37b13ceec287b9b3a6260a9c'
COMPLETE_FIXED_HOLD_PROGRAM_SHA = 'b14961063d35897b55b1e34be7b67ebfde4765f172e8d4221bf61b10f30858c1'
BOUNDED_CONTACT_IDS = frozenset((COMPLETE_K200_BOUNDED_ID, COMPLETE_FIXED_HOLD_ID))
COMPLETE_K200_CAUSAL_IDS = frozenset((COMPLETE_K200_CAUSAL_ID, *BOUNDED_CONTACT_IDS))
COMPLETE_K200_IDS = frozenset((COMPLETE_K200_ID, *COMPLETE_K200_CAUSAL_IDS))
COMPLETE_K200_SOURCES = {COMPLETE_K200_ID: COMPLETE_K200_SOURCE_SHA, COMPLETE_K200_CAUSAL_ID: COMPLETE_K200_CAUSAL_SOURCE_SHA,
                         COMPLETE_K200_BOUNDED_ID: COMPLETE_K200_BOUNDED_SOURCE_SHA,
                         COMPLETE_FIXED_HOLD_ID: COMPLETE_FIXED_HOLD_SOURCE_SHA}
BOUNDED_PROGRAMS = {BOUNDED_RETURN_ID: BOUNDED_RETURN_PROGRAM_SHA,
                    COMPLETE_K200_BOUNDED_ID: COMPLETE_K200_BOUNDED_PROGRAM_SHA,
                    COMPLETE_FIXED_HOLD_ID: COMPLETE_FIXED_HOLD_PROGRAM_SHA}
HELD_PARAMETER_HASHES = frozenset((HELD_PARAMETERS_SHA, HELD_K200_PARAMETERS_SHA, HELD_K1000_PARAMETERS_SHA))
POSITIVE_RETURN_ID = 'fixed_passive_positive_direction26_v1'
POSITIVE_RETURN_SHA = '61290dddf6d2891c3a330bb3d7bec6dde76c76df789722505ef6b2114b4bd792'
PROTOCOLS = {
    PROFILE_ID: ('fixed_free_burden_start_reverse26_v1', 'free_burden_start_reverse26'),
    BOUNDED_RETURN_ID: ('fixed_bounded_free_burden_return26_v1', 'bounded_free_burden_return26'),
    HELD_PROFILE_ID: ('fixed_positive_p82_load60_loaded_release26_v1', 'positive_p82_load60_loaded_release26'),
    COMPLETE_K200_ID: ('fixed_positive_k200_separated_complete26_v1', 'positive_k200_separated_complete26'),
    COMPLETE_K200_CAUSAL_ID: ('causal_positive_k200_complete26_v1', 'positive_k200_causal_complete26'),
    COMPLETE_K200_BOUNDED_ID: ('causal_positive_k200_bounded_complete26_v1', 'positive_k200_bounded_complete26'),
    COMPLETE_FIXED_HOLD_ID: ('causal_positive_fixed_hold_complete26_v1', 'positive_fixed_hold_complete26'),
    POSITIVE_RETURN_ID: (POSITIVE_RETURN_ID, 'free_positive_direction26'),
}
PARAMETER_HASHES = {
    'edf7444f00364c683fbbe66b6ac3adea2d1e44f29fd1d3b89f8b118adf7f7da2': (.8, .35),
    '3ecd146d36d61a70ca01b1212d4dfca7f296f7c5d99965cd5d020e634cfc7f9b': (1.5, .35),
    'd0e42656b7380b323a38afdbdeba5f1efc1447ceb16f064fda8793af2e1e81d1': (.8, .15),
    HELD_K200_PARAMETERS_SHA: (1.5, .35),
    HELD_K1000_PARAMETERS_SHA: (1.5, .35),
    COMPLETE_K200_LOCAL08_PARAMETERS_SHA: (.8, .35),
}
PROGRAM_HASHES = {
    'broker': '9109e0f23e7f2804ec733be5f380eab9267f3d761c49e7c2d6d93f61f1229ceb',
    'A': '4812f27a332439cb965544351d235b661f34662df0f5a27730e4dc1ec679de85',
    'B': '5f8204f864f2bf237c1231bf7a07ae622defca01bbdabfbe8a86f1635258250a',
    'C': '4812f27a332439cb965544351d235b661f34662df0f5a27730e4dc1ec679de85',
    'controller': '7233efeab525b5f4a70c64bbfc37f9e6d88b7a2e44c5ad395a5d37aa4c7058ad',
    'legacy': '25c29d883fec79ac8a900f64036504fb581ba0006c72d2288c442b56a2590742',
    'producer': 'c5e2594a117207cb05b2b148cd6a96e7926f0b7d173bf06fc0a5ec5b3cc2eabd',
    'B_preload': 'c761f671b0658b47e7b1653d6c8446470877e3c6d8a5002120e0ad8e1728cff9',
}

# The original controller remains the default. A second controller must carry
# the exact reviewed source and software evidence, not just a new ELF hash.
SHARED_FREE_CONTROLLER_SHA = '224a2f760cf89cda355b2e92b8745070b7ec6dc305e80a3687b73ec33e737a8c'
SHARED_FREE_SOURCE_SHA = '71668a48ef5e53cff7676a30ebf56031d89beeac50395946761256745498ef76'
SHARED_FREE_SOURCE_REVIEW_SHA = '5c792515b16e84c5585d395505abcf793abbc228646aeab63dbd3c3de9be2a69'
SHARED_FREE_SOFTWARE_SHA = '238fe658b38863424f738c60e0199e1b4598f017c148e21df1a0963fe81aff2c'


def checked(ref):
    if type(ref) is not dict or set(ref) != {'path', 'sha256'}:
        raise ValueError('Exact immutable runtime reference required')
    path = Path(ref['path'])
    if not path.is_absolute():
        raise ValueError('Absolute immutable runtime input required')
    value = path.read_bytes()
    if hashlib.sha256(value).hexdigest() != ref['sha256']:
        raise ValueError('Immutable runtime input changed: '+str(path))
    return value


def read(ref):
    return json.loads(checked(ref))


def validate_controller(value):
    for key in ('controller', 'node_source', 'node_software'):
        checked(value[key])
    digest = value['controller']['sha256']
    if digest == PROGRAM_HASHES['controller']:
        if value['node_source']['sha256'] != 'a02eb950215c38c7c259e33b6dd7a51428ab47ccaede430c90759f0cc86d2855':
            raise ValueError('Unselected controller/source/software combination')
        return digest
    if (digest != SHARED_FREE_CONTROLLER_SHA
            or value['node_source']['sha256'] != SHARED_FREE_SOURCE_SHA
            or value['node_software']['sha256'] != SHARED_FREE_SOFTWARE_SHA):
        raise ValueError('Unselected controller/source/software combination')
    software = read(value['node_software'])
    if software['node_source']['sha256'] != SHARED_FREE_SOURCE_REVIEW_SHA:
        raise ValueError('Shared controller source review differs')
    source = read(software['node_source'])
    if (software['software_pass'] is not True
            or software['controller'] != value['controller']
            or source['candidate'] != value['controller']
            or source['node_source'] != value['node_source']):
        raise ValueError('Shared controller qualification binding differs')
    return digest


def profile_scope(value):
    """Select an exact retained protocol; this never admits physical execution."""
    profile_id = value.get('profile_id')
    if profile_id not in PROTOCOLS or value.get('role') not in ('active', 'passive'):
        raise ValueError('Unselected runtime profile or role')
    if (value['parameter_reference']['sha256'] in (HELD_K200_PARAMETERS_SHA, HELD_K1000_PARAMETERS_SHA)
            and (profile_id not in (HELD_PROFILE_ID, COMPLETE_K200_ID, *BOUNDED_CONTACT_IDS) or value['role'] != 'active')):
        raise ValueError('Selected K200/K1000 parameters require an explicitly selected active profile')
    if (value['parameter_reference']['sha256'] == COMPLETE_K200_LOCAL08_PARAMETERS_SHA
            and (profile_id not in COMPLETE_K200_IDS or value['role'] != 'active')):
        raise ValueError('Selected K200 local0.8 parameters require the active complete-cycle profile')
    if profile_id in COMPLETE_K200_IDS:
        selected_parameters = (BOUNDED_CONTACT_PARAMETER_HASHES
                               if profile_id in BOUNDED_CONTACT_IDS
                               else COMPLETE_K200_PARAMETER_HASHES)
        if value['role'] != 'active' or value['parameter_reference']['sha256'] not in selected_parameters:
            raise ValueError('Complete cycle requires an exact selected active parameter bundle')
        if profile_id == COMPLETE_K200_CAUSAL_ID and value['parameter_reference']['sha256'] != COMPLETE_K200_LOCAL08_PARAMETERS_SHA:
            raise ValueError('Causal complete cycle retains the selected K200 local0.8 setting')
        for key in ('source_profile', 'source_geometry'):
            if value[key]['sha256'] != COMPLETE_K200_SOURCES[profile_id]:
                raise ValueError('Complete K200 source/geometry differs from the selected input')
            checked(value[key])
        clearance = value['clearance']
        if type(clearance) not in (float, int) or not .195 <= clearance <= .205:
            raise ValueError('Complete K200 entry requires 195..205 mrad clearance')
    elif profile_id == HELD_PROFILE_ID:
        if value['role'] != 'active' or value['parameter_reference']['sha256'] not in HELD_PARAMETER_HASHES:
            raise ValueError('Direct-loaded profile requires an exact selected active parameter bundle')
        if (value['source_profile']['sha256'] != HELD_SOURCE_SHA
                or value['source_geometry']['sha256'] != HELD_GEOMETRY_SHA):
            raise ValueError('Direct-loaded source or geometry differs from the qualified protocol')
        checked(value['source_profile']); checked(value['source_geometry'])
        clearance = value['clearance']
        if type(clearance) not in (float, int) or not .022 <= clearance <= .026:
            raise ValueError('Direct-loaded entry requires 22..26 mrad clearance')
    elif profile_id == POSITIVE_RETURN_ID:
        if value['role'] != 'passive' or value['parameter_reference']['sha256'] != HELD_PARAMETERS_SHA:
            raise ValueError('Positive directional return is passive-only with the frozen baseline')
        if any(value[key]['sha256'] != POSITIVE_RETURN_SHA for key in ('source_profile','source_geometry')):
            raise ValueError('Retained positive return waveform/geometry required')
        checked(value['source_profile']); checked(value['source_geometry'])
        clearance=value['clearance'];step=25/65535
        if (type(clearance) not in (float,int)
                or not .15+.040+step <= clearance <= (-328.99126610741183+334.6834718193886)-.15-.215-step):
            raise ValueError('Retained positive return entry clearance exceeded')
    elif profile_id == BOUNDED_RETURN_ID:
        if any(value[key]['sha256'] != BOUNDED_RETURN_SOURCE_SHA for key in ('source_profile','source_geometry')):
            raise ValueError('Exact bounded measurement/return source required')
        checked(value['source_profile']); checked(value['source_geometry'])
        from free_burden_start_reverse26 import valid_clearance
        valid_clearance(value['clearance'])
    else:
        from free_burden_start_reverse26 import valid_clearance
        valid_clearance(value['clearance'])
    return PROTOCOLS[profile_id]


def environment_reference(kind):
    name = 'DM_UNLOADED_'+kind
    path, digest = os.environ.get(name), os.environ.get(name+'_SHA256')
    if not path or not digest:
        raise ValueError('Missing explicitly bound '+kind+' runtime input')
    return dict(path=path, sha256=digest)


@lru_cache(maxsize=8)
def _profile(path, digest):
    value = read(dict(path=path,sha256=digest))
    if (value.get('schema') != 1 or value.get('profile_id') not in PROTOCOLS
            or value.get('role') not in ('active','passive')
            or value.get('hardware_admission') is not False):
        raise ValueError('Wrong unloaded runtime profile/scope')
    if type(value['anchor']) is not int or not 0 <= value['anchor'] < 65535:
        raise ValueError('Exact native source anchor required')
    protocol, face = profile_scope(value)
    checked(value['plan'])
    if value['profile_id'] in BOUNDED_PROGRAMS:
        bundle = read(value['source_bundle'])
        for key in ('source_binary','source_cpp','plan_header','build','build_info','component_review'):
            checked(bundle[key])
        if bundle['source_binary']['sha256'] != BOUNDED_PROGRAMS[value['profile_id']]:
            raise ValueError('Unselected bounded return producer')
        info = read(bundle['build_info'])
        if (info['source_sha256'] != bundle['source_cpp']['sha256']
                or info['plan_header_sha256'] != bundle['plan_header']['sha256']
                or read(bundle['component_review']).get('passed') is not True):
            raise ValueError('Bounded return source component identity/qualification differs')
        if value['profile_id'] in BOUNDED_CONTACT_IDS:
            for key in ('projection_header', 'schedule_header', 'replay', 'original_profile'):
                checked(bundle[key])
            if (info['bounded_return_header_sha256'] != bundle['projection_header']['sha256']
                    or info['bounded_return_plan_sha256'] != bundle['schedule_header']['sha256']
                    or bundle['original_profile']['sha256'] != COMPLETE_K200_CAUSAL_SOURCE_SHA):
                raise ValueError('Bounded contact projection or nominal geometry identity differs')
            if value['profile_id'] == COMPLETE_FIXED_HOLD_ID:
                checked(bundle['base_projection_header'])
                checked(bundle['profile'])
                if bundle['profile']['sha256'] != value['source_profile']['sha256']:
                    raise ValueError('Fixed hold source bundle and declared profile differ')
    parameter_ref = value['parameter_reference']
    if parameter_ref['sha256'] not in PARAMETER_HASHES:
        raise ValueError('Unselected unloaded parameters')
    params = read(parameter_ref)
    expected_k = {HELD_K200_PARAMETERS_SHA: 200., COMPLETE_K200_LOCAL08_PARAMETERS_SHA: 200.,
                  HELD_K1000_PARAMETERS_SHA: 1000.}.get(parameter_ref['sha256'], 20.)
    if (len(params) != 59 or params['stiffness'] != expected_k
            or (params['local_damping'],params['coupling_damping']) != PARAMETER_HASHES[parameter_ref['sha256']]):
        raise ValueError('Unloaded parameter bundle differs')
    value['parameters'] = params
    if value['role'] == 'active':
        for key in ('model_selection','model_audit','node_software','node_source',
                    'controller','recorder_entry','recorder_pins','recorder_review','recorder'):
            checked(value[key])
        validate_controller(value)
        model, audit = read(value['model_selection']), read(value['model_audit'])
        if (model['parameters'] != params or model['plan'] != value['plan']
                or model['protocol'] != protocol or model['release_face'] != face
                or audit['model_selection'] != value['model_selection'] or audit['audit_passed'] is not True):
            raise ValueError('Current model/parameter/source binding differs')
        if read(value['node_software'])['software_pass'] is not True:
            raise ValueError('Selected controller software is unqualified')
    return value


def profile():
    ref = environment_reference('PROFILE')
    # Detect a changed file even when this interpreter has already imported it.
    checked(ref)
    return copy.deepcopy(_profile(ref['path'],ref['sha256']))


def launch_pins():
    pins = read(environment_reference('LAUNCH_PINS'))
    if set(pins) != set(PROGRAM_HASHES)|{'recovery'}:
        raise ValueError('Complete selected graph and prepared recovery required')
    selected = dict(PROGRAM_HASHES)
    selected_profile = profile()
    profile_id = selected_profile['profile_id']
    if selected_profile['role'] == 'active':
        selected['controller'] = validate_controller(selected_profile)
    if profile_id in BOUNDED_PROGRAMS:
        selected['producer'] = BOUNDED_PROGRAMS[profile_id]
    for key, digest in selected.items():
        if pins[key]['sha256'] != digest:
            raise ValueError('Unselected runtime executable: '+key)
        checked(pins[key])
    recovery = read(pins['recovery'])
    if recovery.get('passed') is not True:
        raise ValueError('Actual normal recovery is not prepared')
    for key in ('transition_source','tests','bindings','plan'):
        checked(recovery[key])
    task = read(read(recovery['plan'])['task_plan'])
    if task.get('runtime_profile') != environment_reference('PROFILE'):
        raise ValueError('Prepared recovery belongs to another runtime profile')
    return pins
