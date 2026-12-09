#!/usr/bin/env python3
"""Assemble cancellation-aware owners from exact reviewed runtime selections.

This writes a new software bundle only. It never imports ROS, changes current
status, starts a process, or grants hardware admission.
"""
import argparse
import ast
import copy
import json
from pathlib import Path
import shutil

from current_operating_request import checked, read, reference


def write_new(path, value):
    with Path(path).open('x') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')
    return reference(path)


def replace_one(source, old, new):
    if source.count(old) != 1:
        raise ValueError('Selected positioning owner structure changed: ' + old)
    return source.replace(old, new)


def positioning_source(source):
    replacements = [
        ('import b_positioning_task_context as context',
         'from operator_cancellation import OwnedParentCancellation\n'
         'import b_positioning_task_context as context'),
        ('parent=None;rc=None;problem=None;outer=None;started=time.monotonic();result={};emergency=None',
         'parent=None;rc=None;problem=None;outer=None;started=time.monotonic();result={};emergency=None;operator_cancel=None'),
        (' while parent.poll()is None and time.monotonic()<started+70:\n  pump()',
         " operator_cancel=OwnedParentCancellation(Path(_config['phase']['closed_marker']).parent,parent)\n"
         ' while parent.poll()is None and time.monotonic()<started+70:\n'
         '  operator_cancel.poll()\n  pump()'),
        ('finally:\n node.destroy_node();rclpy.shutdown()',
         'finally:\n node.destroy_node();rclpy.shutdown()\n'
         ' if operator_cancel is not None:operator_cancel.close()'),
        ("context.terminal_metadata(dict(trial=_config['trial_id'],",
         'context.terminal_metadata(dict(operator_cancellation=operator_cancel.result '
         "if operator_cancel is not None else None,trial=_config['trial_id'],"),
    ]
    result = source
    for old, new in replacements:
        result = replace_one(result, old, new)
    original_tree, selected_tree = ast.parse(source), ast.parse(result)
    def functions(tree):
        return {node.name:ast.dump(node, include_attributes=False)
                for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)}
    if functions(original_tree) != functions(selected_tree):
        raise ValueError('An original positioning function changed')
    return result


def build(selection_reference, output):
    selection = read(selection_reference)
    candidate = read(selection['cancellation_candidate'])
    package = read(selection['cancellation_package'])
    if (not candidate['passed'] or candidate['hardware_admission'] is not False
            or not package['passed'] or package['hardware_admission'] is not False
            or package['candidate'] != selection['cancellation_candidate']):
        raise ValueError('Reviewed software cancellation candidate required')
    for item in package['files']:
        checked(item)
    component = candidate['frozen_component']
    component_data = checked(component)
    families = read(candidate['family_candidate'])
    registry = read(selection['positioning_registry'])
    controller = selection['controller']
    checked(controller)
    for family in families['families'].values():
        if family['controller'] != controller:
            raise ValueError('All main families must select the current controller')
        owner = read(family['selected_owner'])
        if owner.get('operator_cancellation_component', {}).get('sha256') != component['sha256']:
            raise ValueError('Selected main owner lacks the reviewed cancellation relay')
        for item in owner['files']:
            checked(item)
    output = Path(output).resolve()
    output.mkdir()
    (output/'owners').mkdir()
    (output/'positioning').mkdir()
    owners, changes = {}, []
    for key, entry in registry['entries'].items():
        old_build_reference = entry['build']
        previous = read(old_build_reference)
        owner_reference = previous['owner']
        if owner_reference['path'] not in owners:
            owner = read(owner_reference)
            old_root = Path(owner_reference['path']).parent
            pins = {item['path']:item for item in owner['files']}
            for path in old_root.rglob('*.py'):
                if pins.get(str(path.resolve())) != reference(path):
                    raise ValueError('Unpinned positioning owner input: ' + str(path))
            for item in owner['files']:
                checked(item)
            new_root = output/'owners'/('owner%02d' % (len(owners)+1))
            shutil.copytree(old_root, new_root,
                            ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
            original = old_root/'run_positioning.py'
            selected = new_root/'run_positioning.py'
            selected.write_text(positioning_source(original.read_text()))
            (new_root/'operator_cancellation.py').write_bytes(component_data)
            # Historical metadata remains an explicit input; no physical credit
            # or full-entry credit transfers to this new owner.
            (new_root/'BUILD.json').rename(new_root/'TEMPLATE-BUILD.json')
            owner = dict(owner, previous_cancellation_template=owner_reference,
                         builder=reference(__file__),
                         files=[reference(p) for p in sorted(new_root.rglob('*.py'))],
                         operator_cancellation_component=reference(new_root/'operator_cancellation.py'),
                         operator_cancellation_candidate=True,
                         hardware_admission=False, full_entry_qualified=False,
                         physical_execution_qualified=False)
            new_owner = write_new(new_root/'BUILD.json', owner)
            owners[owner_reference['path']] = new_owner
            changes.append(dict(original=reference(original), selected=reference(selected),
                                original_owner=owner_reference, selected_owner=new_owner))
        build_root = output/'positioning'/key
        build_root.mkdir()
        selected_build = dict(previous, owner=owners[owner_reference['path']],
                              previous_cancellation_template=old_build_reference,
                              hardware_admission=False, full_entry_qualified=False,
                              operator_cancellation_candidate=True)
        entry['build'] = write_new(build_root/'BUILD.json', selected_build)
    family_reference = write_new(output/'FAMILIES.json', families)
    registry_reference = write_new(output/'POSITIONING.json', registry)
    return write_new(output/'ASSEMBLY.json', dict(
        passed=True, builder=reference(__file__), selection=selection_reference,
        family_packages=family_reference, positioning_registry=registry_reference,
        cancellation_component=component, positioning_owner_changes=changes,
        main_families=len(families['families']), positioning_actions=len(registry['entries']),
        positioning_owners=len(owners), numerical_rules_changed=False,
        controller_or_source_rebuilt=False, hardware_admission=False,
        complete_entry_qualified=False, execution_ready=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--selection', type=Path, required=True)
    parser.add_argument('--sha256', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = build(dict(path=str(args.selection.resolve()), sha256=args.sha256), args.output)
    print(json.dumps(result))


if __name__ == '__main__':
    main()
