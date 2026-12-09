"""Bind each reviewed controller to its actual-command replay consumer."""
from pathlib import Path
from build_unloaded_runtime import reference
from unloaded_runtime_context import (
    PROGRAM_HASHES, SHARED_FREE_CONTROLLER_SHA, SHARED_FREE_SOURCE_REVIEW_SHA,
    SHARED_FREE_SOFTWARE_SHA, read, checked,
)

CONSUMER_REVIEWS = {
    PROGRAM_HASHES['controller']: 'f15c053b3e52429e3fd4d115a7e7e2cf5d2b5db7ba95703529feb7cf142e61c1',
    SHARED_FREE_CONTROLLER_SHA: '65274f25d1715bf0ba818b8eb94398a472aa8bd0f9af1898a07f529681d33edf',
}


def validate(controller_sha, consumer_ref):
    if (controller_sha not in CONSUMER_REVIEWS
            or consumer_ref['sha256'] != CONSUMER_REVIEWS[controller_sha]):
        raise ValueError('Selected controller/replay consumer mismatch')
    consumer = read(consumer_ref)
    if consumer['passed'] is not True:
        raise ValueError('Controller replay consumer is unqualified')
    for item in [consumer['binary'], consumer['source'], *consumer['dependencies']]:
        checked(item)
    if controller_sha == SHARED_FREE_CONTROLLER_SHA:
        if (consumer['controller']['sha256'] != controller_sha
                or consumer['controller_source_review']['sha256'] != SHARED_FREE_SOURCE_REVIEW_SHA
                or consumer['controller_software']['sha256'] != SHARED_FREE_SOFTWARE_SHA
                or consumer['baseline_uses_shared_allocation'] is not True
                or consumer['comparison_uses_shared_allocation'] is not True):
            raise ValueError('Shared controller replay provenance differs')
        for key in ('controller', 'controller_source_review', 'controller_software'):
            checked(consumer[key])
    return consumer


def for_build(build, workspace, controller_sha):
    if build.get('controller_sha', PROGRAM_HASHES['controller']) != controller_sha:
        raise ValueError('Evaluator belongs to another controller')
    selected = build.get('controller_replay') or reference(
        Path(workspace)/'session1587-positive-P82-interval-cycle001/ACTUAL-REPLAY-CONSUMER001.json')
    return selected, validate(controller_sha, selected)
