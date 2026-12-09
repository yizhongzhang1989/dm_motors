"""Validate pre-dispatch, active, and post-STOP state without dropping commands."""
import math
from replay_startup_state import validate as validate_startup


def validate(states, trace, *, stop_fence, performance_end):
    if not trace or not states or not all(math.isfinite(v) for v in (stop_fence, performance_end)):
        raise ValueError('Finite complete protocol context required')
    if stop_fence < performance_end:
        raise ValueError('STOP preceded required performance window')
    last_time = float(trace[-1]['host_time'])
    last_count = int(trace[-1]['command_count'])
    origins = [states[0]['origin_a'], states[0]['origin_b']]
    active, terminal = [], []
    for row in states:
        if row['command_count'] and (row['gain_scale'] != 1 or row['recovery_scale'] != 1):
            source, uncertainty = row['source_time'], row['source_time_uncertainty']
            if (not all(math.isfinite(v) for v in (source, uncertainty)) or uncertainty < 0
                    or source-uncertainty <= max(stop_fence, last_time)
                    or row['command_count'] != last_count
                    or [row['origin_a'], row['origin_b']] != origins
                    or row['gain_scale'] != 0 or row['recovery_scale'] != 0
                    or row['quality'] != 1 or not row['output_inhibited']):
                raise ValueError('Changed active state is not proven post-STOP empty output')
            for name in ('target_a', 'target_b'):
                q = row[name]
                if q['mode'] != 1 or any(q[k] != 0 for k in ('position', 'velocity', 'kp', 'kd', 'torque', 'velocity_limit', 'current_ratio')):
                    raise ValueError('Post-STOP published output is nonempty')
            terminal.append(dict(source_time=source, uncertainty=uncertainty,
                                 command_count=last_count, after_stop_s=source-uncertainty-stop_fence,
                                 after_last_dispatch_s=source-uncertainty-last_time))
        else:
            if terminal:
                raise ValueError('Control resumed after terminal output withdrawal')
            active.append(row)
    result = validate_startup(active, trace)
    result.update(terminal_states=terminal, all_state_count=len(states),
                  trace_rows_retained=len(trace), normal_stop_fence=stop_fence,
                  performance_end=performance_end,
                  scope='Every state classified; all actual dispatch pairs retained. '
                        'Nonunit active gain remains rejected. Post-STOP empty output '
                        'requires completed performance window and no later dispatch.')
    return result
