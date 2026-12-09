"""The retained nominal contact input with a declared projected hold reference.

The C source latches its first successfully published projected reference at
or after 10 s. It requests max(latch, nominal) subsequently, so withdrawal does
not first step inward. The original projection and all independent guards
remain active. This declares an input; it predicts no contact or settling.
"""
from bounded_k200_contact26 import *
from bounded_k200_contact26 import entry as nominal_entry

PROFILE_ID = 'positive_bounded_fixed_hold_p246_to_p82_d1638_cycle26_v1'
PROTOCOL = 'causal_positive_fixed_hold_complete26_v1'
FACE = 'positive_fixed_hold_complete26'


def entry(positions):
    result = nominal_entry(positions)
    result.update(profile_id=PROFILE_ID,protocol=PROTOCOL,release_face=FACE,
        fixed_contact_hold=True,hold_reference_policy=dict(
            version='first_published_projection_at10_max_nominal_v1',
            start_seconds=10.,commit_after_publication=True,
            hold_until_nominal_catches_up=True,constant_reference_not_constant_torque=True))
    return result
