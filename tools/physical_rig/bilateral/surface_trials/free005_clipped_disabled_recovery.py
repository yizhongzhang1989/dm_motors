"""Fresh disabled reference for the explicit transport disabled restoration within separately bound .40rad clipped free bounds trial.

Uses the original raw decoder/time/thermal/effort checks with the prospectively
selected local contact entry geometry. The original150mrad free reserve is enforced during disabled recovery too.
No motor I/O, encoder rebasing or permission to enable any motor.
"""
import math
from bilateral_free_disabled_recovery import decode_disabled, BIN, PORTS
from free_leader_bidirectional005_clipped import physical_entry as entry, TRAVEL
from free_leader_bidirectional005_clipped import physical_bounds as position_bounds, physical_sample as check_sample


def pose_from_native(snapshot, row, now_ns, after_ns):
    n = decode_disabled(row)
    axis = n['axis']
    if not (after_ns < n['ns'] <= now_ns and now_ns-n['ns'] < 20_000_000):
        raise ValueError('Disabled native feedback must follow STOP and be fresh')
    anchor = snapshot[PORTS[axis]]['state']
    if not anchor['absolute_position_valid']:
        raise ValueError('No absolute calibration anchor')
    # Check the frozen pretrial geometry, not a newly invented posttrial zero.
    entry({a: snapshot[p]['state']['position'] for a,p in PORTS.items()})
    delta = (n['position']-anchor['native_position']+12.5) % 25-12.5
    absolute = anchor['position']+delta
    if not all(math.isfinite(v) for v in (delta,absolute,n['velocity'],n['torque'])):
        raise ValueError('Nonfinite native/calibration value')
    if abs(delta)>TRAVEL or abs(n['velocity'])>.5 or abs(n['torque'])>.8:
        raise ValueError('Disabled physical guard exceeded')
    if max(n['mos_temperature'],n['rotor_temperature']) >= (48 if axis==3 else 50):
        raise ValueError('Temperature guard exceeded')
    check_sample(axis, absolute, anchor['position'], n['velocity'])
    lo,hi = position_bounds(axis,anchor['position'])
    if absolute-BIN < lo or absolute+BIN > hi:
        raise ValueError('Disabled local contact entry spatial guard exceeded')
    return dict(native=n,absolute_estimate=absolute,uncertainty_rad=BIN,
                native_delta=delta,anchor_absolute=anchor['position'],
                anchor_native=anchor['native_position'],
                method='genuine prior absolute snapshot plus wrapped native delta',
                spatial_bounds=[lo,hi],scope='disabled transport disabled restoration within separately bound .40rad clipped free bounds restoration only')


def terminal_reference(snapshot, latest, now_ns, stop_ns):
    if set(latest)!={1,2,3}:
        raise ValueError('All three axes need independent raw disabled evidence')
    return {str(i):pose_from_native(snapshot,latest[i],now_ns,stop_ns) for i in (1,2,3)}
