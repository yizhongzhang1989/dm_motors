#!/usr/bin/env python3
"""Freeze the operating request validator into reviewed runtime consumers.

This is a software-only builder. It changes parameter admission, never source
waveforms, controller binaries, geometry, STOP bodies or numerical scoring.
"""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import shutil

import operating_admission as policy


CONTEXT_HASHES = frozenset((
    '898ed601dfc1a968548f079f5f4d7526d06e51ba533d85373ac17764f636496f',
    '66d3e6f67851effae40208073ebaf614ccc1d99421724d3f8a7e99cff988ca1c',
    '3d7723fbff6e1fb1767f918f619d442a6d3603b6261929b816d5b549b737819d'))


def replace_one(source, old, new):
    if source.count(old) != 1:
        raise ValueError('Selected consumer structure changed: ' + old[:100])
    return source.replace(old, new)


def context_source(source):
    if hashlib.sha256(source.encode()).hexdigest() not in CONTEXT_HASHES:
        raise ValueError('Unreviewed context template')
    source = replace_one(source, 'from pathlib import Path\n',
                         'from pathlib import Path\nfrom operating_admission import profile_parameters as operating_parameter_values\n')
    source = replace_one(source, "    profile_id = value.get('profile_id')\n",
                         "    profile_id = value.get('profile_id')\n"
                         "    operating = operating_parameter_values(value)\n"
                         "    if value.get('role') == 'active' and operating is None:\n"
                         "        raise ValueError('Active operating runtime requires its immutable operating request')\n")
    source = replace_one(source,
        "    if (value['parameter_reference']['sha256'] in (HELD_K200_PARAMETERS_SHA, HELD_K1000_PARAMETERS_SHA)",
        "    if (operating is None and value['parameter_reference']['sha256'] in (HELD_K200_PARAMETERS_SHA, HELD_K1000_PARAMETERS_SHA)")
    source = replace_one(source,
        "    if (value['parameter_reference']['sha256'] == COMPLETE_K200_LOCAL08_PARAMETERS_SHA",
        "    if (operating is None and value['parameter_reference']['sha256'] == COMPLETE_K200_LOCAL08_PARAMETERS_SHA")
    for name in ('selected_parameters', 'HELD_PARAMETER_HASHES'):
        source = replace_one(source,
            "value['role'] != 'active' or value['parameter_reference']['sha256'] not in " + name + ':',
            "value['role'] != 'active' or (operating is None and value['parameter_reference']['sha256'] not in " + name + '):')
    if 'NEGATIVE_PARAMETERS =' in source:
        source = replace_one(source,
            "value['role']!='active' or value['parameter_reference']['sha256']not in NEGATIVE_PARAMETERS:",
            "value['role']!='active' or (operating is None and value['parameter_reference']['sha256']not in NEGATIVE_PARAMETERS):")
    start = source.index("    parameter_ref = value['parameter_reference']\n")
    end = source.index("    value['parameters'] = params\n", start) + len("    value['parameters'] = params\n")
    original = source[start:end]
    source = source[:start] + (
        "    operating = operating_parameter_values(value)\n"
        "    if operating is None:\n" + ''.join('    ' + line for line in original.splitlines(True)) +
        "    else:\n        params = operating\n        value['parameters'] = params\n") + source[end:]
    ast.parse(source)
    return source


def preparer_source(source):
    source = replace_one(source,
        "    if parameter_reference['sha256'] not in PARAMETER_HASHES:\n",
        "    if role == 'active' and not provenance.get('operating_parameters'):\n"
        "        raise ValueError('Active preparation requires an immutable operating request')\n"
        "    if parameter_reference['sha256'] not in PARAMETER_HASHES and not provenance.get('operating_parameters'):\n")
    source = replace_one(source,
        'scope=dict(profile_id=profile_id,role=role,parameter_reference=parameter_reference,',
        'scope=dict(profile_id=profile_id,role=role,task_id=task_id,provenance=provenance,parameter_reference=parameter_reference,')
    ast.parse(source)
    return source


def build(selection, output):
    """Selection names immutable bundles and tooling directories to freeze."""
    selection = policy.read(selection)
    output = Path(output).resolve()
    output.mkdir()
    mapping, builds, rows = {}, {}, []
    for name, item in selection['roots'].items():
        if not name or '..' in Path(name).parts or Path(name).is_absolute():
            raise ValueError('Relative package root required')
        if 'build' in item:
            value = policy.read(item['build'])
            old = Path(item['build']['path']).parent
            entries = value.get('files')
            if entries is None:
                # The older positive runtime records original inputs and the
                # few exact replacements, rather than a current files array.
                pins = value['inputs'] + [row['after'] for row in value['changes']]
                for entry in pins:
                    policy.checked(entry)
                allowed = {(Path(row['path']).name, row['sha256']) for row in pins}
                entries = [policy.reference(path) for path in sorted(old.rglob('*.py'))]
                if any((Path(row['path']).name, row['sha256']) not in allowed for row in entries):
                    raise ValueError('Legacy runtime contains an unreviewed file')
            for entry in entries:
                policy.checked(entry)
            builds[name] = (item['build'], value)
        else:
            manifest = policy.read(item['manifest'])
            for entry in manifest['files']:
                policy.checked(entry)
            old = Path(item['directory'])
        new = output/name
        shutil.copytree(old, new, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
        mapping[str(old)] = str(new)
        for path in new.rglob('unloaded_runtime_context.py'):
            original = old/path.relative_to(new)
            path.write_text(context_source(original.read_text()))
            shutil.copyfile(Path(policy.__file__), path.with_name('operating_admission.py'))
            rows.append(dict(original=policy.reference(original), selected=policy.reference(path),
                             change='Operating parameter admission; all remaining context functions unchanged'))
        preparer = new/'prepare_unloaded_profile.py'
        if preparer.exists():
            original = old/'prepare_unloaded_profile.py'
            preparer.write_text(preparer_source(original.read_text()))
            rows.append(dict(original=policy.reference(original), selected=policy.reference(preparer),
                             change='Require bound request before plan parser or output creation'))
    def mapped(path):
        for old, new in sorted(mapping.items(), key=lambda item: -len(item[0])):
            if path == old or path.startswith(old + '/'):
                return new + path[len(old):]
        return path
    # Files are copied once per package, not regenerated per knob setting.
    # Build metadata keeps historical reviews as historical evidence.
    selected = {}
    for name, (old_ref, value) in builds.items():
        root = output/name
        value = dict(value, previous_operating_template=old_ref,
                     builder=policy.reference(__file__), operating_policy=policy.reference(Path(policy.__file__)),
                     hardware_admission=False, operating_workflow_hardware_qualified=False,
                     parameter_admission_candidate=True)
        value['files'] = [policy.reference(p) for p in sorted(root.rglob('*.py'))]
        recorder = root/'active/recorder'
        supervisor = root/'active/supervisor'
        if (recorder/'ENTRY-PINS.json').exists():
            (recorder/'ENTRY-PINS.json').rename(recorder/'TEMPLATE-ENTRY-PINS.json')
            value['static_recorder_pins'] = policy.write_new(recorder/'ENTRY-PINS.json', dict(
                mode='physical_bound_raw_first_v1', entry_path=str(recorder/'entry.py'),
                recorder=policy.reference(recorder/'ab_qualified_recorder.py'),
                files=[policy.reference(p) for d in (supervisor, recorder)
                       for p in sorted(d.rglob('*.py')) if not p.name.startswith('parent_runner.')]))
        # Only current selection fields move; audit provenance stays immutable.
        for key in ('source_profile', 'source_geometry', 'recorder_entry', 'recorder', 'runtime_build'):
            item = value.get(key)
            if isinstance(item, dict) and set(item) == {'path', 'sha256'}:
                path = mapped(item['path'])
                if path != item['path']:
                    value[key] = policy.reference(path)
        if isinstance(value.get('evaluators'), dict):
            value['evaluators'] = {k:policy.reference(mapped(v['path'])) for k,v in value['evaluators'].items()}
        path = root/'BUILD.json'
        # The copied original remains available under an explicit name.
        path.rename(root/'TEMPLATE-BUILD.json')
        selected[name] = policy.write_new(path, value)
    result = dict(schema=1, assembled=True, roots=mapping, builds=selected,
                  changes=rows, policy=policy.reference(Path(policy.__file__)),
                  hardware_admission=False, controller_rebuilt=False,
                  numerical_scoring_changed=False, source_waveforms_changed=False,
                  complete_entry_qualified=False, qualification_required=True)
    return policy.write_new(output/'ASSEMBLY.json', result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--selection', type=Path, required=True)
    parser.add_argument('--selection-sha256', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = build(dict(path=str(args.selection.resolve()), sha256=args.selection_sha256), args.output)
    print(json.dumps(result))


if __name__ == '__main__':
    main()
