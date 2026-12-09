"""Leader/follower dashboard using the shared two-motor operator transport."""

import math

from dm_motor_control.paired_dashboard import ApiError, DashboardServer, PairedDashboard, run_dashboard
from dm_motor_interfaces.msg import LeadFollowState
from dm_motor_interfaces.srv import LeadFollowControl


FLOAT_FIELDS = ("kp", "kd")
EDITABLE = ("swap_roles", "direction", *FLOAT_FIELDS)
PARAMETERS = (*EDITABLE, "leader", "follower", "rate", "feedback_timeout", "target_validity")


def validate_settings(settings):
    if not isinstance(settings, dict) or set(settings) != set(EDITABLE):
        raise ApiError(400, "settings must contain exactly the editable follow parameters")
    for name in ("swap_roles",):
        if type(settings[name]) is not bool:
            raise ApiError(400, f"{name} must be boolean")
    if type(settings["direction"]) is not int or settings["direction"] not in (-1, 1):
        raise ApiError(400, "direction must be 1 or -1")
    result = dict(settings)
    for name in FLOAT_FIELDS:
        value = settings[name]
        if type(value) not in (int, float):
            raise ApiError(400, f"{name} must be numeric")
        try:
            value = float(value)
        except OverflowError as error:
            raise ApiError(400, f"{name} exceeds numeric range") from error
        if not math.isfinite(value):
            raise ApiError(400, f"{name} must be finite")
        result[name] = value
    if result["kp"] < 0 or not 0 <= result["kd"] <= 5:
        raise ApiError(400, "Host kp must be nonnegative; native kd must be 0..5")
    return result


class Dashboard(PairedDashboard):
    package = "dm_motor_lead_follow"
    node_name = "lead_follow_dashboard"
    label = "Lead Follow"
    state_type = LeadFollowState
    control_type = LeadFollowControl
    parameters = PARAMETERS
    motor_names = ("leader", "follower")
    active_label = "FOLLOWING"
    validate_settings = staticmethod(validate_settings)


def main():
    run_dashboard(Dashboard)
