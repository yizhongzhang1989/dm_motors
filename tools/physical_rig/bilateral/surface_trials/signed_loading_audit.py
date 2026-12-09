"""Independent saved-record verification; never publishes or admits motion."""
import itertools
import numpy as np


def verify_guards(commands):
    rows = [r for r in commands if r['phase'] != 'neutral']
    if not rows:
        raise ValueError('No source guard records')
    for row in rows:
        frame = bytes.fromhex(row['guard_frame_hex'])
        q = ((frame[1] << 8) | frame[2]) * 25 / 65535 - 12.5
        v = ((frame[3] << 4) | (frame[4] >> 4)) * 100 / 4095 - 50
        if (frame[0] not in (3, 19) or q != row['guard_native_p']
                or v != row['guard_native_v']):
            raise ValueError('Guard raw feedback mismatch')
    keys = ('position', 'velocity', 'kp', 'kd', 'torque',
            'guard_native_p', 'guard_native_v', 'guard_age', 'guard_bound')
    p, v, kp, kd, ff, q, w, age, logged = [
        np.array([r[k] for r in rows], dtype=np.longdouble) for k in keys]
    if not all(np.all(np.isfinite(x)) for x in (p, v, kp, kd, ff, q, w, age, logged)):
        raise ValueError('Nonfinite guard record')
    if not np.all((abs(p) <= 12.5) & (abs(v) <= 50) & (kp >= 0) & (kp <= 500)
                  & (kd >= 0) & (kd <= 5) & (abs(ff) <= 10) & (abs(q) <= 12.5)
                  & (abs(w) <= .5) & (age >= 0) & (age < .006) & (logged <= .70)):
        raise ValueError('Recorded guard violates original domain or limit')
    ep, ev = p-q, v-w
    dkp, dkd = np.longdouble(500)/4095, np.longdouble(5)/4095
    up, uv = np.longdouble(25)/65535 + np.longdouble(.5)*age, np.longdouble(100)/4095
    uncertainty = (kp+dkp)*up+(kd+dkd)*uv+dkp*abs(ep)+dkd*abs(ev)+np.longdouble(20)/4095
    nominal = abs(kp*ep+kd*ev+ff)+uncertainty
    # Compare the physical expression to the logged C++ outward-rounded value.
    roundoff = 64*np.finfo(np.longdouble).eps*(1+abs(kp*ep)+abs(kd*ev)+abs(ff)+uncertainty)
    if not np.all(abs(logged-(nominal+roundoff)) <= 4*np.finfo(float).eps*np.maximum(1, logged)):
        raise ValueError('Logged bound differs from signed interval formula')
    worst = np.zeros(len(rows), dtype=np.longdouble)
    for gp, gd, dp, dv, df in itertools.product((-1, 1), repeat=5):
        torque = (np.clip(kp+gp*dkp, 0, 500)*(ep+dp*up)
                  + np.clip(kd+gd*dkd, 0, 5)*(ev+dv*uv)+ff+df*np.longdouble(20)/4095)
        worst = np.maximum(worst, abs(torque))
    if not np.all(worst <= logged):
        raise ValueError('Logged estimate does not cover an uncertainty corner')
    triangle = ((kp+dkp)*(abs(ep)+up)+(kd+dkd)*(abs(ev)+uv)
                + abs(ff)+np.longdouble(20)/4095)
    return dict(commands_verified=len(rows), corner_checks=32*len(rows),
                maximum_age_s=float(max(age)), maximum_bound=float(max(logged)),
                maximum_old_triangle_bound=float(max(triangle)),
                old_triangle_rejections=int(sum(triangle > .70)),
                minimum_corner_margin=float(min(logged-worst)))
