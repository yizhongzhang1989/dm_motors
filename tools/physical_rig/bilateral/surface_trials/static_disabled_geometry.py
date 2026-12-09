"""Check a fresh startup absolute read against contemporaneous disabled CAN.

An integrated driver position is a quantized estimate, not a fresh RID80 read.
For read-only static acquisition, use the existing physical envelope, independent of the future loading start clearance. This check independently checks
the absolute turn and native coordinate. It grants no permission to enable.
"""
import math
from inclusive_float_interval import contains
from frozen_native_geometry import position as frozen_position

from bilateral_free_disabled_recovery import BIN, PORTS, decode_disabled
from positive_full_cycle_geometry import physical_entry as entry, TRAVEL
from positive_full_cycle_geometry import physical_bounds as position_bounds, physical_sample as check_sample


def check(axis, absolute80, read_ns, native_rows, snapshot):
    if axis not in PORTS or not math.isfinite(absolute80):
        raise ValueError('Finite absolute read and known axis required')
    anchor = snapshot[PORTS[axis]]['state']
    if (not anchor['absolute_position_valid'] or anchor['direction'] != 1
            or anchor['software_offset'] != 0):
        raise ValueError('Unmodified absolute coordinate required')
    entry({a: snapshot[p]['state']['position'] for a, p in PORTS.items()})
    candidates = [decode_disabled(row) for row in native_rows]
    candidates = [n for n in candidates if n['axis'] == axis]
    if not candidates:
        raise ValueError('Missing independently observed native feedback')
    native = min(candidates, key=lambda n: abs(n['ns'] - read_ns))
    separation = abs(native['ns'] - read_ns) * 1e-9
    if separation >= .020:
        raise ValueError('Startup read/native separation exceeds20ms')
    if (abs(native['velocity']) > .5 or abs(native['torque']) > .8
            or max(native['mos_temperature'], native['rotor_temperature'])
            >= (48 if axis == 3 else 50)):
        raise ValueError('Original disabled physical guard exceeded')
    delta = (native['position'] - anchor['native_position'] + 12.5) % 25 - 12.5
    if abs(delta) > TRAVEL:
        raise ValueError('Original native travel guard exceeded')
    check_sample(axis, absolute80, anchor['position'], native['velocity'])
    lo, hi = position_bounds(axis, anchor['position'])
    common_position=frozen_position(anchor['position'],anchor['native_position'],native['position'])
    check_sample(axis,common_position,anchor['position'],native['velocity'])
    if not contains(common_position, BIN, lo, hi):
        raise ValueError('Absolute startup position outside frozen local contact entry envelope')
    # Two independently sampled native/float positions plus maximum admitted
    # inter-sample motion. This is a consistency bound, not stiffness accuracy.
    # The firmware's compact and floating channels need not share an exact
    # zero. Preserve the previously observed coordinate offset, including B's
    # multi-turn reference; do not invent a new encoder zero.
    prior_offset = anchor['position'] - anchor['native_position']
    disagreement = (absolute80 - native['position'] - prior_offset + 12.5) % 25 - 12.5
    consistency_bound = 2 * BIN + .5 * separation
    if abs(disagreement) > consistency_bound:
        raise ValueError('Absolute/native startup coordinates disagree')
    return dict(axis=axis, absolute80=absolute80, read_ns=read_ns,
                common_frame_position=common_position,
                interval_uncertainty_applied_to='native displacement in frozen calibration',
                native=native, separation_s=separation,
                native_delta=delta, spatial_bounds=[lo, hi],
                prior_coordinate_offset=prior_offset,
                disagreement_rad=disagreement,
                consistency_bound_rad=consistency_bound,
                scope='Disabled startup geometry only; no motion admission')
