"""Bounded coherent snapshots around a static paired32 acquisition.

The original prospective pose remains the anchor. A changed pose or invalid
disabled state fails before skew can request another observation.
"""
from pathlib import Path
import math

from coherent_entry_snapshot import acquire, MAXIMUM_READS, TOTAL_SECONDS, FRESH_SECONDS
from passive_return_entry import native_state, frozen_state, SampleSeparationError
from unloaded_runtime_context import read

POLICY = 'static_paired32_coherent_boundaries_v1'


def verify_snapshot(snapshot, anchor, previous=None, *, coherent=True):
    from static_held_entry import compare
    for port in ('8081', '8082', '8088'):
        state = snapshot['snapshot'][port]['state']
        if (state['phase'] != 0 or state['status'] != 0
                or any(state.get(k) for k in ('host_fault', 'device_fault', 'active_source', 'target_active'))):
            raise ValueError('Paired boundary requires all three axes disabled and fault-free')
    current = native_state(snapshot)
    compare(current, native_state(anchor))
    if previous is not None:
        compare(current, native_state(previous))
    return frozen_state(snapshot) if coherent else current


class StaticPairedBoundaries:
    def __init__(self, profile, phase, initial):
        from static_entry_profile import validate
        self.anchor = validate(profile, phase)
        verify_snapshot(initial, self.anchor, coherent=False)
        self.before = None
        self.records = dict(policy=POLICY)

    def __call__(self, boundary, fresh, directory):
        from unloaded_task_context import file_reference as reference
        if boundary not in ('before', 'after') or boundary in self.records:
            raise ValueError('One declared before and after boundary required')
        if (boundary == 'after') != (self.before is not None):
            raise ValueError('Paired boundary order differs')
        try:
            value = acquire(fresh, lambda s: verify_snapshot(s, self.anchor, self.before), directory)
            if boundary == 'before':
                self.before = value
            return value
        finally:
            path = Path(directory)/'RESULT.json'
            if path.exists():
                self.records[boundary] = reference(path)


def verify_records(result, profile):
    """Reconstruct both selected snapshots and every rejected skew attempt."""
    records = result.get('boundary_snapshots', {})
    if set(records) != {'policy', 'before', 'after'} or records['policy'] != POLICY:
        raise ValueError('Complete coherent paired boundary records required')
    anchor = read(profile['provenance']['fresh'])
    previous = None
    for boundary in ('before', 'after'):
        evidence = read(records[boundary])
        attempts = evidence['attempts']
        if (evidence['passed'] is not True or evidence['error'] is not None
                or evidence['maximum_reads'] != MAXIMUM_READS
                or evidence['maximum_seconds'] != TOTAL_SECONDS
                or evidence['fresh_call_budget_seconds'] != FRESH_SECONDS
                or evidence['read_only'] is not True or evidence['physical_retry'] is not False
                or not 1 <= len(attempts) <= MAXIMUM_READS):
            raise ValueError('Unqualified paired boundary acquisition')
        times = [evidence[k] for k in ('started', 'finished', 'deadline')]
        if (not all(type(v) in (float, int) and math.isfinite(v) for v in times)
                or evidence['deadline'] != evidence['started'] + TOTAL_SECONDS
                or not evidence['started'] <= evidence['finished'] < evidence['deadline']):
            raise ValueError('Paired boundary exceeded its original time budget')
        for number, attempt in enumerate(attempts, 1):
            snapshot = read(attempt['snapshot'])
            if (attempt['number'] != number
                    or not evidence['started'] <= attempt['started'] <= snapshot['checked_at'] <= attempt['finished'] <= evidence['finished']
                    or attempt['started'] + FRESH_SECONDS > evidence['deadline']):
                raise ValueError('Invalid paired boundary attempt chronology')
            try:
                verify_snapshot(snapshot, anchor, previous)
            except SampleSeparationError:
                if number == len(attempts) or attempt.get('coherence_only') is not True or attempt.get('passed'):
                    raise ValueError('Only an earlier skew attempt can be discarded')
            else:
                if number != len(attempts) or attempt.get('passed') is not True:
                    raise ValueError('Acquisition continued after a coherent boundary')
        selected = read(result[boundary])
        if selected != snapshot:
            raise ValueError('Paired result substituted its selected boundary')
        previous = selected
    return True
