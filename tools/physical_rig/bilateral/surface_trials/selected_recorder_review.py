"""Qualify the selected recorder entry and emit its consumer's exact receipt schema.

The three CLI cases exit before ROS initialization. Existing raw-recorder and
scope evidence is retained; this does not grant motor or recording admission.
"""
import copy
import json
from pathlib import Path
import subprocess
import time

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked


def qualify(*, entry, pins, previous_review, environment, output):
    checked(entry)
    entry_path = Path(entry['path'])
    pin_data = read(pins)
    review = copy.deepcopy(read(previous_review))
    output = Path(output)
    if (pin_data['entry_path'] != str(entry_path)
            or pin_data['mode'] != 'physical_bound_raw_first_v1'
            or pin_data['recorder']['sha256'] != review['recorder']['sha256']):
        raise ValueError('Selected entry or unchanged raw recorder differs')
    output.mkdir()
    results = {}
    cases = (
        ('selftest', ['--entry-selftest'], {}, 0, None),
        ('private', ['--entry-selftest'], {'ROS_DOMAIN_ID': '121'}, 1, 'domain0/local0'),
        ('unbound', [], {}, 1, 'Physical parent config and digest are mandatory'),
    )
    for name, arguments, updates, expected, rejection in cases:
        directory = output / name
        directory.mkdir()
        command = ['/usr/bin/python3', '-B', str(entry_path), '--output', str(directory), *arguments]
        result = subprocess.run(command, env=dict(environment, **updates),
                                capture_output=True, text=True, timeout=20)
        passed = result.returncode == expected and (rejection is None or rejection in result.stderr)
        receipt = put(output / (name + '-review.json'), dict(
            passed=passed, returncode=result.returncode, expected_returncode=expected,
            stdout=result.stdout, stderr=result.stderr, command=command,
            source=entry, pins=pins, hardware_IO=False))
        if not passed:
            raise ValueError('Selected recorder CLI failed: ' + receipt['path'])
        results[name] = receipt
    review.update(at=time.monotonic(), passed=True, entry=entry, pins=pins,
                  recorder=pin_data['recorder'], selftest=results['selftest'],
                  rejections=[results['private'], results['unbound']],
                  prior_review=previous_review, builder=reference(Path(__file__)),
                  scope='Actual selected recorder CLI selftest and exact expected rejection codes; retained raw and scope evidence. No hardware admission.',
                  hardware_admission=False)
    return put(output / 'REVIEW.json', review)
