#!/usr/bin/env python3
"""Freeze a qualified preparation without registering or launching hardware."""
import argparse
import json
from pathlib import Path
import time

from current_operating_request import checked, read, reference
from prepare_current_operation import put


def freeze(prepared_reference, qualification_reference):
    prepared = read(prepared_reference)
    root = Path(prepared_reference['path']).parent
    qualification = read(qualification_reference)
    catalog = read(prepared['catalog'])
    if (prepared_reference != reference(root / 'PREPARED-OPERATION.json')
            or prepared['passed'] is not True or prepared['preparation_only'] is not True
            or prepared['hardware_admission'] is not False or prepared['session_registered'] is not False
            or qualification['passed'] is not True or qualification['catalog'] != prepared['catalog']
            or qualification['entry'] != catalog['entry']
            or qualification['hardware_admission'] is not False):
        raise ValueError('One exact qualified preparation required')
    checked(catalog['entry'])
    for item in [qualification['preparation_review'], *qualification['full_case_entry_reviews']]:
        if read(item)['passed'] is not True:
            raise ValueError('Full preparation composition qualification required')
    spec = read(prepared['sequence_spec'])
    if (prepared['sequence_spec'] != reference(root / 'SEQUENCE-SPEC.json')
            or time.monotonic() >= spec['preparation_deadline']
            or any((root / name).exists() for name in
                   ('STOP', 'CLOSED.json', 'SEQUENCE-OWNER-INTENT.json', 'PREPARATION-FAILURE.json'))):
        raise ValueError('Preparation has changed, expired, stopped or failed')
    for item in catalog['template_files']:
        if reference(root / item['relative'])['sha256'] != item['file']['sha256']:
            raise ValueError('Generated execution program differs from qualified template')
        checked(item['file'])
    request = spec['request']
    if read(reference(root / 'REMAINING-REQUESTS-v2.json'))['requests'] != [request]:
        raise ValueError('Frozen request differs from prepared sequence data')
    files = {}

    def add(item):
        checked(item)
        previous = files.get(item['path'])
        if previous is not None and previous != item:
            raise ValueError('Conflicting immutable references')
        files[item['path']] = item

    # Keep the last actually exercised dependency set while dependency reduction
    # is separately audited. Do not recursively accumulate newer task packages.
    baseline = catalog['baseline_execution_package']
    add(baseline)
    for item in read(baseline)['files']:
        add(item)
    for item in (prepared_reference, qualification_reference, prepared['catalog'],
                 reference(__file__), catalog['entry']):
        add(item)
    for item in catalog['operation_components']:
        add(item)
    for item in catalog['template_files']:
        add(reference(root / item['relative']))
    for name in ('ENTRY-STATUS.json', 'INITIAL-FRESH.json', 'ROUTE-PREPARATION.json',
                 'REQUEST-PREPARATION.json', 'SEQUENCE-SPEC.json', 'PLAN.json',
                 'CANDIDATE-PLAN.json', 'EFFECTIVE-PLAN.json', 'REMAINING-WORKFLOW-DESIGN.json',
                 'REMAINING-REQUESTS-v2.json', 'EXECUTION-ADAPTER-MANIFEST.json'):
        add(reference(root / name))
    for item in (request['parameters'], request['operating_parameters']):
        add(item)
    package = put(root / 'EXECUTION-PACKAGE.json', dict(
        passed=True, execution_ready=True, at=time.monotonic(), source=reference(__file__),
        files=list(files.values()), preparation=prepared_reference,
        software_qualification=qualification_reference, baseline_execution_package=baseline,
        resource_caps=spec['resource_caps'], route_caps=spec['route_caps'],
        sequence_spec=prepared['sequence_spec'], family_packages=reference(root / 'REMAINING-FAMILIES-v2.json'),
        sequence_requests=reference(root / 'REMAINING-REQUESTS-v2.json'),
        sequence_driver=reference(root / 'remaining_driver.py'),
        execution_plan_preparer=reference(root / 'prepare_execution_plan.py'),
        launcher=reference(root / 'launch_remaining.py'),
        no_minimum_cumulative_duration=True, hardware_admission=False,
        physical_execution_qualified=False, automatic_retry=False, goal_complete=False))
    put(root / 'PREPARATION-READY.json', dict(
        passed=True, execution_package=package, original_plan=reference(root / 'PLAN.json'),
        effective_plan=reference(root / 'EFFECTIVE-PLAN.json'),
        hardware_admission=False, physical_calls=0))
    return package


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prepared', type=Path, required=True)
    parser.add_argument('--prepared-sha256', required=True)
    parser.add_argument('--qualification', type=Path, required=True)
    parser.add_argument('--qualification-sha256', required=True)
    args = parser.parse_args()
    print(json.dumps(freeze(
        dict(path=str(args.prepared.resolve()), sha256=args.prepared_sha256),
        dict(path=str(args.qualification.resolve()), sha256=args.qualification_sha256))))
