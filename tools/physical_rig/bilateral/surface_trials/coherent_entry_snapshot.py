"""Finite read-only acquisition, before any physical intent or source launch.

Each existing wrapper.fresh() has a two-second HTTP acquisition bound. Reserve
that entire bound before a call: at most three reads within one six-second
budget, including verification and evidence writes. Only A/C sample skew may
request another read. Never retry a pose, fault, ownership or provenance error.
"""
import hashlib
import json
from pathlib import Path
import time

from passive_return_entry import SampleSeparationError

MAXIMUM_READS = 3
TOTAL_SECONDS = 6.
FRESH_SECONDS = 2.


def write(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, allow_nan=False)
        stream.write('\n')
    return dict(path=str(path.resolve()), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def acquire(fresh, verify, directory, *, clock=time.monotonic):
    directory = Path(directory)
    directory.mkdir()  # One acquisition per declared stage, never overwrite.
    started = clock()
    deadline = started + TOTAL_SECONDS
    attempts = []
    passed = False
    error = None
    try:
        for number in range(1, MAXIMUM_READS + 1):
            if clock() + FRESH_SECONDS > deadline:
                raise TimeoutError('No remaining budget for a complete fresh read')
            row = dict(number=number, started=clock())
            attempts.append(row)
            try:
                initial = fresh()
                row['snapshot'] = write(directory/f'snapshot-{number}.json', initial)
                if clock() >= deadline:
                    raise TimeoutError('Entry snapshot acquisition deadline exceeded')
                verify(initial)
                if clock() >= deadline:
                    raise TimeoutError('Entry verification deadline exceeded')
            except SampleSeparationError as problem:
                row.update(error=repr(problem), coherence_only=True, finished=clock())
                continue
            except BaseException as problem:
                row.update(error=repr(problem), coherence_only=False, finished=clock())
                raise
            row.update(passed=True, finished=clock())
            passed = True
            return initial
        raise SampleSeparationError('No coherent A/C entry in three read-only samples')
    except BaseException as problem:
        error = repr(problem)
        raise
    finally:
        write(directory/'RESULT.json', dict(
            passed=passed, started=started, finished=clock(), deadline=deadline,
            maximum_reads=MAXIMUM_READS, maximum_seconds=TOTAL_SECONDS,
            fresh_call_budget_seconds=FRESH_SECONDS, attempts=attempts, error=error,
            read_only=True, physical_retry=False))
