"""Conditional free-B dynamics for the current Leader-reference controller.

This is a local, fixed-A branch model, not a hardware stability certificate.
The complete controller must first be checked by linked-core replay. Codec
switching, saturation, dry friction and active effort-budget clipping are not
linear systems and are deliberately outside this model's scope.
"""
from dataclasses import dataclass, asdict
import math
import numpy as np
from scipy import sparse


@dataclass(frozen=True)
class Parameters:
    inertia: float
    viscous_friction: float
    actuator_tau: float
    native_velocity_delay: float
    reported_velocity_tau: float
    reported_velocity_delay: float
    position_age: float
    velocity_age: float
    native_d: float = 2.0
    spring_slope: float = 40.0
    own_d: float = .2
    own_tau: float = .030
    brake_slope: float = 0.0
    host_period: float = .002
    integration_step: float = 1 / 32000
    command_delay_cycles: int = 1

    def validate(self):
        values = asdict(self)
        if not all(math.isfinite(v) and v >= 0 for v in values.values()):
            raise ValueError('Finite nonnegative parameters required')
        if min(self.inertia, self.host_period, self.integration_step) <= 0:
            raise ValueError('Positive inertia and clock periods required')
        n = self.host_period / self.integration_step
        if abs(n - round(n)) > 1e-10 or n < 1:
            raise ValueError('Host period must contain whole integration steps')
        if self.brake_slope not in (0., .5):
            raise ValueError('Only inactive/capped or unsaturated brake branches')
        if self.command_delay_cycles not in (0, 1):
            raise ValueError('Only zero or one assumed command cycle delay')


def cycle(p: Parameters):
    """One sampled cycle, with zero or one assumed command cycle delay.

    Physical torque: tau_dot=(u-D*v_delayed-tau)/actuator_tau.
    Host, at fixed A: u=-K*q_delayed-own_d*LP(v)-brake_slope*v.
    A's LP8 velocity is an external forcing, not positive B feedback.
    Device and returned-velocity delays are separate uncertain parameters.
    """
    p.validate()
    h = p.integration_step
    layout, count = {}, 0

    def reserve(name, length):
        nonlocal count
        indices = np.arange(count, count + length)
        count += length
        layout[name] = indices
        return indices

    q = reserve('position', math.ceil(p.position_age / h) + 1)
    v = reserve('velocity', math.ceil(p.native_velocity_delay / h) + 1)
    returned_delay = p.reported_velocity_delay + p.velocity_age
    rv = reserve('reported_velocity', math.ceil(returned_delay / h) + 1)
    torque, own, pending, applied = reserve('scalars', 4)
    identity = np.eye(count)

    def delayed(indices, delay):
        offset = delay / h
        lo = math.floor(offset)
        fraction = offset - lo
        result = (1 - fraction) * identity[indices[lo]]
        if fraction:
            result = result + fraction * identity[indices[lo + 1]]
        return result

    physical = identity.copy()
    for history in (q, v, rv):
        for j in range(1, len(history)):
            physical[history[j]] = identity[history[j - 1]]
    alpha = 1. if p.actuator_tau == 0 else -math.expm1(-h / p.actuator_tau)
    tr = ((1 - alpha) * identity[torque] + alpha *
          (identity[applied] - p.native_d * delayed(v, p.native_velocity_delay)))
    physical[torque] = tr
    exponent = p.viscous_friction * h / p.inertia
    phi1 = 1. if exponent == 0 else -math.expm1(-exponent) / exponent
    if abs(exponent) < 1e-4:
        phi2 = .5 + exponent * (-1/6 + exponent * (1/24 - exponent/120))
    else:
        phi2 = (1 - phi1) / exponent
    physical[v[0]] = math.exp(-exponent) * identity[v[0]] + h / p.inertia * phi1 * tr
    physical[q[0]] = identity[q[0]] + h * phi1 * identity[v[0]] + h*h / p.inertia * phi2 * tr
    alpha = 1. if p.reported_velocity_tau == 0 else -math.expm1(-h / p.reported_velocity_tau)
    physical[rv[0]] = (1 - alpha) * identity[rv[0]] + alpha * physical[v[0]]

    event = identity.copy()
    event[applied] = identity[pending]
    reported = delayed(rv, returned_delay)
    alpha = 1. if p.own_tau == 0 else -math.expm1(-p.host_period / p.own_tau)
    own_next = (1 - alpha) * identity[own] + alpha * reported
    event[own] = own_next
    event[pending] = (-p.spring_slope * delayed(q, p.position_age)
                      - p.own_d * own_next - p.brake_slope * reported)
    if p.command_delay_cycles == 0:
        event[applied] = event[pending]
    steps = round(p.host_period / h)
    matrix = ((sparse.csr_matrix(physical) ** steps) @ sparse.csr_matrix(event)).toarray()
    return matrix, dict(parameters=asdict(p), dimension=count,
                        command_application_delay=p.host_period*p.command_delay_cycles,
                        scope='Local unsaturated full-free branch at fixed A; no hardware qualification')


def spectrum(matrix, period=.002):
    values, vectors = np.linalg.eig(matrix)
    residual = np.max(np.linalg.norm(matrix @ vectors - vectors * values, axis=0))
    order = np.argsort(abs(values))[::-1]
    radius = float(max(abs(values)))
    return dict(radius=radius, growth_per_s=math.log(radius)/period,
                eigenvector_residual=float(residual), leading=[dict(
                    real=float(values[i].real), imag=float(values[i].imag),
                    frequency_hz=float(np.angle(values[i])/(2*math.pi*period)))
                    for i in order[:4]])
