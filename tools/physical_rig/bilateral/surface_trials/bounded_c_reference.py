"""Offline P82/D1638 measured-state reference kernel, with no motor I/O.

This computes a command-domain candidate only. It is not a state verifier,
physical stopping model, adaptive source, or hardware admission. In particular,
the original B projection is retained; measured B never rebases that envelope.
A production adapter would need independently authenticated, raw-matched inputs
and independent history-dependent target validation, neither provided here.
"""
from dataclasses import dataclass
import math

from positive_full_cycle35_p164 import (
    POSITION_BIN, physical_sample, physical_bounds, physical_entry,
)

P_CODE, D_CODE = 82, 1638
KP, KD = (P_CODE + .5)*500/4095, (D_CODE + .5)*5/4095
DKP, DKD = 500/4095, 5/4095
LIMIT = .70
RATE = .350/10.5
GUARD_AGE = math.nextafter(.006, 0.)
ROUND_RESERVE = 1e-12  # Additional conservative arithmetic reserve, not tolerance.


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def source_bound(target_p, measured_p, measured_v, age):
    """Original signed nominal expression plus all original uncertainty terms."""
    require(all(finite(v) for v in (target_p, measured_p, measured_v, age)),
            'nonfinite source input')
    require(abs(target_p) <= 12.5 and abs(measured_p) <= 12.5 and
            abs(measured_v) <= .5 and 0 <= age < .006,
            'original source range/freshness boundary')
    ep, ev = target_p-measured_p, -measured_v
    uncertainty = ((KP+DKP)*(POSITION_BIN+.5*age)+(KD+DKD)*100/4095
                   +DKP*abs(ep)+DKD*abs(ev)+20/4095)
    return math.nextafter(abs(KP*ep+KD*ev)+uncertainty+ROUND_RESERVE, math.inf)


def source_interval(measured_p, measured_v, age):
    """Intersect four affine inequalities for |KP*e-KD*w|+DKP*|e|.

    No fitted resistance, estimated plant trajectory, or cancellation of the
    uncertainty terms. Returned endpoints still require exact-target checking.
    """
    source_bound(measured_p, measured_p, measured_v, age)  # Validate domain.
    constant = ((KP+DKP)*(POSITION_BIN+.5*age)+(KD+DKD)*100/4095
                +DKD*abs(measured_v)+20/4095+ROUND_RESERVE)
    lo, hi = -12.5-measured_p, 12.5-measured_p
    for s in (-1, 1):
        for t in (-1, 1):
            coefficient = s*KP+t*DKP
            edge = (LIMIT-constant+s*KD*measured_v)/coefficient
            if coefficient > 0:
                hi = min(hi, edge)
            else:
                lo = max(lo, edge)
    require(lo <= hi, 'empty source interval')
    return measured_p+lo, measured_p+hi


def center(code):
    require(type(code) is int and 0 <= code < 65535, 'invalid position code')
    return -12.5+(code+.5)*POSITION_BIN


def nominal_interval(origin_c_native, origins):
    """Original entry and travel checks, including original global B projection.

    This is explicitly a nominal projection, not a physical transmission or
    stopping-distance guarantee. It must not be rebased on current B position.
    """
    physical_entry(origins)
    require(finite(origin_c_native) and
            -12.5+POSITION_BIN <= origin_c_native-.4 <
            origin_c_native+.4 <= 12.5-POSITION_BIN, 'native origin headroom')
    b_lo, b_hi = physical_bounds(2, origins[2])
    lo = max(math.nextafter(origin_c_native-.4+2*POSITION_BIN, math.inf),
             origin_c_native+origins[2]-b_hi+POSITION_BIN)
    hi = min(math.nextafter(origin_c_native+.4-2*POSITION_BIN, -math.inf),
             origin_c_native+origins[2]-b_lo-POSITION_BIN)
    require(lo <= hi, 'empty nominal geometry interval')
    return lo, hi


def instantaneous_nominal_interval(c_native_position, positions, origins):
    """Additional unit-transfer projection, intersected with the original one.

    This only tightens command selection. It does not bound stored energy,
    coupling compliance, plant acceleration or motion after a STOP.
    """
    intervals = []
    for axis in (1, 2, 3):
        low, high = physical_bounds(axis, origins[axis])
        low, high = low+POSITION_BIN, high-POSITION_BIN
        if axis == 3:
            intervals.append((c_native_position+low-positions[axis],
                              c_native_position+high-positions[axis]))
        else:
            intervals.append((c_native_position+positions[axis]-high,
                              c_native_position+positions[axis]-low))
    return max(v[0] for v in intervals), min(v[1] for v in intervals)


@dataclass(frozen=True)
class State:
    time: float
    reference: float
    code: int
    c_feedback_count: int
    c_sample_time: float


@dataclass(frozen=True)
class Selection:
    state: State
    request: dict
    source_bound: float
    source_interval: tuple[float, float]
    nominal_interval: tuple[float, float]
    instantaneous_nominal_interval: tuple[float, float]
    clamped: bool
    hardware_admission: bool = False
    physical_motion_guaranteed: bool = False


def step(previous, *, now, go, direction, c_sample_time, c_feedback_count,
         c_native_position, c_velocity, positions, velocities, sample_times,
         origins, origin_c_native):
    """One causal reference update; an empty feasible intersection means STOP.

    The continuous reference advances at most RATE*dt, then quantizes to a
    native code center. Position codes can change by one code per short update;
    their individual finite differences are not a physical velocity claim.
    Clamping updates the saved reference, so no unbounded reference winds up.
    """
    require(type(previous) is State and all(finite(v) for v in
            (now, go, previous.time, previous.reference, previous.c_sample_time,
             c_sample_time)), 'invalid clock/reference state')
    require(type(direction) is int and direction in (-1, 0, 1), 'invalid direction')
    require(0 <= go <= previous.time < now < go+26. and
            now-previous.time < .020, 'fixed GO deadline or update gap')
    require(type(c_feedback_count) is int and type(previous.c_feedback_count) is int
            and c_feedback_count >= previous.c_feedback_count > 0,
            'reordered or invalid C feedback count')
    require(previous.c_sample_time <= c_sample_time <= now and
            0 <= now-c_sample_time < .006, 'stale or reordered C sample')
    require((c_feedback_count == previous.c_feedback_count) ==
            (c_sample_time == previous.c_sample_time), 'count/time inconsistency')
    require(set(positions) == set(velocities) == set(sample_times) == {1, 2, 3},
            'all three axis observations required')
    for axis in (1, 2, 3):
        require(finite(sample_times[axis]) and go <= sample_times[axis] <= now and
                now-sample_times[axis] < .020, 'axis freshness boundary')
        physical_sample(axis, positions[axis], origins[axis], velocities[axis])
    require(sample_times[3] == c_sample_time and velocities[3] == c_velocity,
            'C sample identity inconsistency')
    require(abs(previous.reference-center(previous.code)) <= POSITION_BIN/2+1e-14,
            'reference/code state inconsistent')
    # Reserve the whole original feedback validity interval. A future adapter
    # must still recheck the actual sample at publication.
    source = source_interval(c_native_position, c_velocity, GUARD_AGE)
    nominal = nominal_interval(origin_c_native, origins)
    instantaneous = instantaneous_nominal_interval(c_native_position, positions, origins)
    lo = max(source[0], nominal[0], instantaneous[0])
    hi = min(source[1], nominal[1], instantaneous[1])
    require(lo <= hi, 'empty joint command interval')
    first = max(0, math.ceil((lo+12.5)/POSITION_BIN-.5))
    last = min(65534, math.floor((hi+12.5)/POSITION_BIN-.5))
    # Floating boundary conversion never admits a target outside the original gate.
    while first <= last and (center(first) < lo or source_bound(
            center(first), c_native_position, c_velocity, GUARD_AGE) > LIMIT):
        first += 1
    while first <= last and (center(last) > hi or source_bound(
            center(last), c_native_position, c_velocity, GUARD_AGE) > LIMIT):
        last -= 1
    require(first <= last, 'no encodable admissible target')
    low_center, high_center = center(first), center(last)
    # Do not jump the reference to recover from a suddenly inadmissible state.
    require(low_center <= previous.reference <= high_center,
            'previous reference outside current admissible centers; STOP')
    proposed = previous.reference+direction*RATE*(now-previous.time)
    reference = min(high_center, max(low_center, proposed))
    code = min(last, max(first, round((reference+12.5)/POSITION_BIN-.5)))
    target = center(code)
    bound = source_bound(target, c_native_position, c_velocity, GUARD_AGE)
    require(bound <= LIMIT and nominal[0] <= target <= nominal[1],
            'quantized candidate violates original guard')
    require(abs(reference-previous.reference) <= RATE*(now-previous.time)+1e-14,
            'reference slew exceeded')
    require(direction*(reference-previous.reference) >= -1e-14,
            'reference changed against requested direction')
    request = dict(mode=1, position=target, velocity=0., kp=KP, kd=KD, torque=0.)
    return Selection(State(now, reference, code, c_feedback_count, c_sample_time),
                     request, bound, source, nominal, instantaneous, reference != proposed)
