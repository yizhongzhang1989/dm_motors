"""Reject nonzero MIT P outside its representable motor-position domain.

Compact POS wraps and cannot establish this domain. Supply a fresh, separately
bound motor-side RID80 position. This check is necessary, not a torque or safety
certificate; a command estimate still needs actual internal-position semantics.
"""
import math


def require_position_domain(kp, motor_position, compact_position, pmax=12.5):
    if any(type(x) not in (int, float) or not math.isfinite(x)
           for x in (kp, motor_position, compact_position, pmax)):
        raise ValueError('Finite gain, fresh RID80, compact position and mapping required')
    if not 0 <= kp <= 500 or pmax <= 0 or abs(compact_position) > pmax:
        raise ValueError('Invalid native gain or compact mapping')
    if kp == 0:
        return  # Position does not contribute to this exact P=0 input.
    if abs(motor_position) > pmax:
        raise ValueError('Nonzero MIT P forbidden: motor RID80 outside position mapping')
    if abs(motor_position-compact_position) > 2*pmax/65535+1e-8:
        raise ValueError('Nonzero MIT P requires direct RID80/compact agreement, without wrapping')


def require_model_position_binding(kp, hardware_motor_position, model_initial_position):
    """A whole-turn translation is not a valid native-P model equivalence."""
    if any(type(x) not in (int, float) or not math.isfinite(x)
           for x in (kp, hardware_motor_position, model_initial_position)) or not 0 <= kp <= 500:
        raise ValueError('Finite position model binding required')
    if kp != 0 and abs(hardware_motor_position-model_initial_position) > 1e-8:
        raise ValueError('Nonzero native P model must retain the hardware motor-position coordinate')
