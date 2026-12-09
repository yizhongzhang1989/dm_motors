"""Check a trial's restoration geometry before creating hardware clients.

This checks the frozen, genuine calibration. It neither supplies a current
position nor admits motion. Runtime raw feedback and startup readback checks
remain mandatory.
"""


def check(snapshot, profile, recovery, startup, physical):
    """Reject mixed trial profiles even when their physical limits coincide."""
    for role, module in (("recovery", recovery), ("startup", startup)):
        if module.entry is not profile.entry:
            raise ValueError(f"{role} uses a different trial entry predicate")
        if module.TRAVEL != profile.TRAVEL:
            raise ValueError(f"{role} uses a different travel limit")
        if (module.position_bounds is not physical.physical_bounds
                or module.check_sample is not physical.physical_sample):
            raise ValueError(f"{role} uses different physical guards")
    positions = {}
    for axis, port in ((1, "8081"), (2, "8082"), (3, "8088")):
        state = snapshot[port]["state"]
        if (not state["absolute_position_valid"] or state["direction"] != 1
                or state["software_offset"] != 0):
            raise ValueError("Genuine unmodified absolute calibration required")
        positions[axis] = state["position"]
    geometry = profile.entry(positions)
    return dict(passed=True, geometry=geometry, motion_admitted=False,
                fresh_feedback_claimed=False, no_hardware_IO=True)
