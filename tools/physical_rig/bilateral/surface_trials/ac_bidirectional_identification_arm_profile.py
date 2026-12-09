"""F61 input with the existing zero-request ARM contract; no device I/O."""
import ac_bidirectional_identification_profile as base

RATE, END = base.RATE, base.END


def codes_at(axis, index, anchor):
    codes=base.codes_at(axis,index,anchor)
    return (*codes[:4],2047) if index==0 else codes


def target_at(axis, index, anchor):
    target=base.target_at(axis,index,anchor)
    if index==0:
        target['torque']=0.
    return target


def metadata(anchor):
    result=base.metadata(anchor)
    result.update(name='AC_bidirectional_AholdP164D819_CdampedD2457_F61_ARM_v3',
                  initial_requested_torque=0.,
                  baseline_compensation_from_plan_index=1,
                  ARM='Existing velocity=0 and requested torque=0 contract unchanged',
                  correction='Only the first A/C target differs from F61v2; this target also '
                             'persists during ARM. Decoded first-target bias is retained, '
                             'not falsely labelled zero physical torque.')
    return result
