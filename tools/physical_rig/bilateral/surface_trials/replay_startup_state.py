"""Distinguish a published empty output from actual dispatched control targets."""
import math


def validate(states, trace):
    if not states or not trace:
        raise ValueError('Nonempty state and dispatch records required')
    origins = [states[0]['origin_a'], states[0]['origin_b']]
    first = float(trace[0]['host_time'])
    if int(trace[0]['command_count']) != 1:
        raise ValueError('First dispatched control pair must be retained')
    pre = []
    active = 0
    previous_count = 0
    for row in states:
        if [row['origin_a'], row['origin_b']] != origins or row['recovery_scale'] != 1:
            raise ValueError('Origin or recovery changed')
        count = row['command_count']
        if type(count) is not int or count < previous_count:
            raise ValueError('Invalid command chronology')
        previous_count = count
        if count:
            if row['gain_scale'] != 1:
                raise ValueError('Dispatched-control state has nonunit gain')
            active += 1
            continue
        source = row['source_time']
        uncertainty = row['source_time_uncertainty']
        if (not all(math.isfinite(v) for v in (source, uncertainty, first))
                or uncertainty < 0 or source + uncertainty >= first):
            raise ValueError('Empty output not proven before first dispatch')
        if row['gain_scale'] != 0:
            raise ValueError('Unexpected empty-output gain')
        for name in ('target_a', 'target_b'):
            target = row[name]
            if target['mode'] != 1 or any(target[k] != 0 for k in
                    ('position', 'velocity', 'kp', 'kd', 'torque', 'velocity_limit', 'current_ratio')):
                raise ValueError('Pre-dispatch output is not the empty target')
        pre.append(dict(source_time=source, uncertainty=uncertainty,
                        before_first_dispatch_s=first-source-uncertainty,
                        command_count=count, gain_scale=row['gain_scale']))
    if not active:
        raise ValueError('No dispatched-control state')
    return dict(origins=origins, pre_dispatch_states=pre, dispatched_states=active,
                state_count=len(states), first_dispatch=first,
                scope='All states validated; empty output only before first control pair. '
                      'No target, feedback, dispatch or performance sample omitted.')
