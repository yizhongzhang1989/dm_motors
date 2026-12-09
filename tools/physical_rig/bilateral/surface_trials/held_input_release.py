"""Offline recovery after independently verified loaded-contact input removal.

Use the existing v6 held-release numerical envelope, not the free-stroke v7
envelope. Callers must verify the pre-zero contact window and actual source
history. This scorer neither commands hardware nor qualifies a whole cycle.
"""
from usability_release_v6 import assess as assess_recovery

VERSION = 'loaded_input_release_v1'


def assess(time, positions, *, observation='native',
           evidence_verified=False, input_removed=False,
           bilateral_active=False, master_unclamped=False,
           held_contact_verified=False, loaded_until_removal_verified=False):
    flags = (held_contact_verified, loaded_until_removal_verified)
    if any(type(value) is not bool for value in flags):
        raise ValueError('Explicit boolean loaded-contact evidence required')
    result = assess_recovery(
        time, positions, observation=observation,
        evidence_verified=evidence_verified, input_removed=input_removed,
        bilateral_active=bilateral_active, master_unclamped=master_unclamped,
        release_kind='held_contact', motion_verified=False)
    result['evidence'] = dict(
        provenance=evidence_verified, input_removed=input_removed,
        bilateral_active=bilateral_active, master_unclamped=master_unclamped,
        held_contact=held_contact_verified,
        loaded_until_actual_removal=loaded_until_removal_verified)
    result['eligible'] = bool(result['eligible'] and all(flags))
    result['status'] = (
        'passed' if result['recovery_numerically_passed'] else 'failed'
    ) if result['eligible'] else 'ineligible'
    result.update(
        release_kind='held_contact',
        loaded_input_release_version=VERSION,
        numerical_envelope='unchanged usability_release_v6 held_contact',
        scope='One loaded-contact release observation; both actual origins and '
              'both independent position observations are required externally.',
        complete_contact_following_cycle_qualified=False,
        full_usability_qualified=False, historical_qualification_credit=False)
    return result
