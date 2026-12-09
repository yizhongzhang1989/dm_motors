"""Bind the physically qualified B678 retreat to the current immutable owner.

This assembles Python bindings only. Both source executables and their original
geometry, governor, raw monitor and STOP implementation remain unchanged.
The separate short retreat is still required from an almost-contact start.
"""
import ast
from pathlib import Path
import shutil

from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked

SOURCE = '289d8a5c1f385d65a158db47dad5b91992777c5172f27ac67417704bdfad9bc0'
GEOMETRY = '8e3e87fd98a53105ad2e04810a2d17acf934c730d2a3dcc21543ff12244c8ff1'
REPLAY = '866124a132a3a88620f85de11aece7f6c316febff1005843697277e165730529'


def build(*, workspace, output, owner_bundle, runtime_build, lifecycle_bundle):
    w, out = Path(workspace), Path(output)
    out.mkdir()
    retained = w / 'session1592b-negative-entry001/candidate'
    actual = ref(w / 'session1592b-negative-entry001/ACTUAL-B678-REVIEW001.json')
    review = read(actual)
    if not all(review[k] is True for k in ('passed', 'normal_positioning_completed',
                                         'stop_and_outer_stop_passed', 'restoration_passed')):
        raise ValueError('Retained long retreat has no complete physical qualification')
    source = ref(retained / 'build/b_governor_stream')
    replay = ref(retained / 'build/actual_replay')
    if (source['sha256'] != SOURCE or replay['sha256'] != REPLAY
            or ref(retained / 'source/directional_geometry.py')['sha256'] != GEOMETRY):
        raise ValueError('Retained long retreat identity changed')
    # The original admitted supervisor and the retained source directory must
    # agree byte for byte; an old review alone cannot authorize changed code.
    admitted = read(ref(w / 'session1592b678-entry-task001/CONFIG.json'))
    pins = {r['sha256'] for r in admitted['reviewed_files']}
    for p in (retained / 'source').glob('*.py'):
        if ref(p)['sha256'] not in pins:
            raise ValueError('Retained Python source absent from original admission: ' + p.name)
    for bundle in (owner_bundle, runtime_build, lifecycle_bundle):
        for item in read(bundle)['files']:
            checked(item)
    source_build = put(out / 'RETAINED-SOURCE.json', dict(
        binary=source, files=[ref(p) for p in sorted((retained / 'source').iterdir()) if p.is_file()],
        compiled_replay=replay, actual_qualification=actual, new_binary_build=False))
    component = put(out / 'SOURCE-COMPONENT.json', dict(passed=True, source_build=source_build,
        actual_qualification=actual, hardware_admission=False,
        scope='Reuse of the unchanged physically qualified B678 source, not a new source test.'))
    tools = Path(__file__).parent
    changes = []

    def transformed(origin, target, replacements):
        text = Path(origin).read_text()
        for before, after, count in replacements:
            if text.count(before) != count:
                raise ValueError('Unrecognized retained binding: ' + before)
            text = text.replace(before, after)
        ast.parse(text)
        target.write_text(text)
        changes.append(dict(origin=ref(origin), output=ref(target), replacements=replacements))

    bindings = out / 'bindings'
    bindings.mkdir()
    transformed(tools / 'b_positioning_profile.py', bindings / 'b_positioning_profile.py', [
        ('Exact short B retreat scope', 'Exact retained B200 retreat scope', 1),
        ('b_outward24_disabled_restoration_v1', 'b_outward200_disabled_restoration_v1', 1),
        ('4a01249f33cfb624f807ffe3fbab2ce7266fbceb5547319660d54edddf65eb4e', SOURCE, 1),
        ('807d055833c66c4e4c496635e7f8f192bf1312a3b03c9fa9fe32539a00249fb1', GEOMETRY, 1),
        ('88f70eca0cdc0d5cc4b7dcf81a89b5a444146957ecc4ba159e255d56c42af61b', REPLAY, 1),
        ('Unselected short B retreat source or geometry', 'Unselected retained B200 source or geometry', 1),
        ("original = read(provenance['static_entry'])", "from b_positioning_chain_entry import static_contract\n    contract = static_contract(profile)\n    original = read(provenance['static_entry'])", 1),
        ("original['execution_contract'] != provenance['execution_contract']", "original['execution_contract'] != contract", 1),
    ])
    # The retained binaries are outside this newly assembled metadata directory.
    transformed(tools / 'prepare_b_positioning_task.py', bindings / 'prepare_b_positioning_task.py', [
        ('duration=30,travel=.04', 'duration=30,travel=.25', 1),
        ('static_entry, source_component, software_fixture=False):', 'static_entry, source_component, software_fixture=False, predecessor_review=None):', 1),
        ('validate(p,current_binding);static_pose(initial,p)', "p['provenance']['entry_binding']=current_binding\n    if predecessor_review is not None:p['provenance']['predecessor_review']=predecessor_review\n    validate(p,current_binding);static_pose(initial,p)", 1),
    ])
    transformed(tools / 'audit_b_positioning.py', bindings / 'audit_b_positioning.py', [
        ('-.04<=delta', '-.25<=delta', 1),
        ('absolute+BIN<=UPPER+.003', 'absolute+BIN<=UPPER-BIN', 1),
        ('q<=UPPER-.024', 'q<=UPPER-.20', 1),
        ('.022<=gap<=.026', '.195<=gap<=.205', 1),
        (".022<=review['upper_clearance']<=.026", ".195<=review['upper_clearance']<=.205", 1),
    ])
    # These modules remain byte-identical but resolve their profile import from
    # this explicit binding directory when preparing the long stage.
    for name in ('preflight_b_positioning_owner.py', 'prepare_unloaded_lifecycle.py'):
        shutil.copyfile(tools / name, bindings / name)
    shutil.copyfile(tools / 'b_positioning_chain_entry.py', bindings / 'b_positioning_chain_entry.py')
    owner = out / 'owner'
    lifecycle = out / 'lifecycle'
    for original, target in ((owner_bundle, owner), (lifecycle_bundle, lifecycle)):
        target.mkdir()
        for item in read(original)['files']:
            shutil.copyfile(item['path'], target / Path(item['path']).name)
        shutil.copyfile(bindings / 'b_positioning_profile.py', target / 'b_positioning_profile.py')
        # Current common preparation/sealing imports know the bounded unloaded
        # protocol. Keep that shared context coherent with the selected owner;
        # B source/profile validation remains in its separate exact module.
        shutil.copyfile(tools / 'unloaded_runtime_context.py', target / 'unloaded_runtime_context.py')
        shutil.copyfile(tools / 'b_positioning_chain_entry.py', target / 'b_positioning_chain_entry.py')
    supervisor = out / 'runtime/positioning/supervisor'
    supervisor.mkdir(parents=True)
    for p in (retained / 'source').glob('*.py'):
        shutil.copyfile(p, supervisor / p.name)
    prior_supervisor = Path(runtime_build['path']).parent / 'positioning/supervisor'
    for name in ('disabled_geometry_binding.py', 'inclusive_float_interval.py',
                 'frozen_native_geometry.py', 'b_disabled_lifecycle_geometry.py'):
        shutil.copyfile(prior_supervisor / name, supervisor / name)
    runtime = put(out / 'runtime/BUILD.json', dict(passed=True, role='positioning',
        builder=ref(__file__), source_component=component,
        files=[ref(p) for p in sorted(supervisor.glob('*.py'))], hardware_admission=False))
    owner_ref = put(owner / 'BUILD.json', dict(passed=True, role='positioning',
        builder=ref(__file__), retained_owner=owner_bundle, runtime_build=runtime,
        files=[ref(p) for p in sorted(owner.glob('*.py'))], hardware_admission=False,
        raw_STOP_and_owner_implementation_unchanged=True))
    lifecycle_ref = put(lifecycle / 'BUILD.json', dict(passed=True, builder=ref(__file__),
        retained_lifecycle=lifecycle_bundle,
        files=[ref(p) for p in sorted(lifecycle.glob('*.py'))], hardware_admission=False,
        wire_startup_retirement_and_restoration_implementation_unchanged=True))
    short = out / 'short-stage'
    short.mkdir()
    short_bindings = short / 'bindings'
    short_bindings.mkdir()
    for p in bindings.glob('*.py'):
        shutil.copyfile(p, short_bindings / p.name)
    transformed(bindings / 'b_positioning_profile.py', short_bindings / 'b_positioning_profile.py', [
        ('b_outward200_disabled_restoration_v1', 'b_outward24_disabled_restoration_v1', 1),
        (SOURCE, '4a01249f33cfb624f807ffe3fbab2ce7266fbceb5547319660d54edddf65eb4e', 1),
        (GEOMETRY, '807d055833c66c4e4c496635e7f8f192bf1312a3b03c9fa9fe32539a00249fb1', 1),
        (REPLAY, '88f70eca0cdc0d5cc4b7dcf81a89b5a444146957ecc4ba159e255d56c42af61b', 1),
        ('retained B200', 'short B24', 2),
    ])
    transformed(bindings / 'prepare_b_positioning_task.py', short_bindings / 'prepare_b_positioning_task.py', [
        ('duration=30,travel=.25', 'duration=30,travel=.04', 1),
    ])
    shutil.copyfile(tools / 'audit_b_positioning.py', short_bindings / 'audit_b_positioning.py')
    short_bundles = {}
    for name, original in (('owner', owner_bundle), ('lifecycle', lifecycle_bundle)):
        target = short / name
        target.mkdir()
        for item in read(original)['files']:
            shutil.copyfile(item['path'], target / Path(item['path']).name)
        for filename in ('b_positioning_profile.py', 'b_positioning_chain_entry.py'):
            shutil.copyfile(short_bindings / filename, target / filename)
        shutil.copyfile(tools / 'unloaded_runtime_context.py', target / 'unloaded_runtime_context.py')
        short_bundles[name] = put(target / 'BUILD.json', dict(passed=True,
            role='positioning', retained_bundle=original, runtime_build=runtime_build,
            files=[ref(p) for p in sorted(target.glob('*.py'))], hardware_admission=False,
            raw_STOP_and_owner_implementation_unchanged=True))
    short_bundles.update(runtime=runtime_build,
        source_component=ref(w / 'session1613-positive-K200-held001/B-retreat-candidate/COMPONENT-REVIEW.json'),
        binding_files=[ref(p) for p in sorted(short_bindings.glob('*.py'))])
    return put(out / 'BUILD.json', dict(passed=True, builder=ref(__file__),
        source_component=component, owner=owner_ref, runtime=runtime, lifecycle=lifecycle_ref,
        binding_files=[ref(p) for p in sorted(bindings.glob('*.py'))], changes=changes,
        shared_context=ref(tools / 'unloaded_runtime_context.py'),
        short_stage=short_bundles,
        source_binary=source, compiled_replay=replay, historical_physical_qualification=actual,
        new_binary_builds=0, new_source_candidates=0, hardware_admission=False,
        scope='Python binding assembly; complete selected entry checks still required.'))
