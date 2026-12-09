"""Resolve a task's cancellation marker from its pinned containing sequence.

A case completion marker may belong to a nested directory. It must not be used
as the sequence-wide operator STOP location. This module performs reads only;
it does not grant motion admission or change a stopped sequence.
"""
from pathlib import Path

from operator_cancellation import read


def cancellation_directory(contract):
    reference = contract['sequence_plan']
    path = Path(reference['path'])
    sequence = read(reference)
    root = path.parent
    case_marker = Path(contract['closed_marker'])
    if (not path.is_absolute() or path.name != 'SEQUENCE.json'
            or str(path.resolve()) != str(path)
            or sequence['phase_directory'] != str(root)
            or sequence['closed_marker'] != str(root/'CLOSED.json')
            or not case_marker.is_absolute() or case_marker.name != 'CLOSED.json'
            or not case_marker.parent.resolve().is_relative_to(root)
            or contract['hardware_admission'] is not sequence['hardware_admission']
            or contract['software_fixture'] is not sequence['software_fixture']
            or contract['automatic_retry'] is not False
            or sequence['automatic_retry'] is not False
            or any(contract[k] != sequence[k] for k in
                   ('phase_start', 'phase_deadline', 'preparation_deadline'))):
        raise ValueError('Task cancellation must belong to its exact containing sequence')
    return root
