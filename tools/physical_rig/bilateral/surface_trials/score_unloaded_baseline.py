"""Score an audited passive baseline and its actual disabled return pose.

No motor/ROS operations. A caller must recheck the same measured reference
against fresh hardware before preparing the paired active task.
"""
import argparse
import json
from pathlib import Path
import numpy as np

import free_burden_start_reverse26 as profile
import unloaded_burden_capture as capture
import unloaded_burden_evidence as measure
from prepare_unloaded_profile import put


def returned_pose(data, fresh):
    axes = {}
    for axis, port in ((1, '8081'), (3, '8088')):
        state = fresh['snapshot'][port]['state']
        initial = measure.window(data['samples'][axis], 0., .4, 5)
        offset = data['loader_audit']['registered_offsets'][axis]
        reference = float(np.median(initial[:, 1])-offset)
        current = state['native_position']
        disabled = (state['phase'] == state['status'] == 0
                    and not state['target_active'] and not state['active_source'])
        error = float(current-reference)
        axes[str(axis)] = dict(initial_native_median=reference,
            current_native=current, error_rad=error, limit_rad=2*measure.POSITION_BIN,
            disabled=disabled, passed=bool(disabled and abs(error) <= 2*measure.POSITION_BIN+1e-12))
    return dict(passed=all(v['passed'] for v in axes.values()), axes=axes,
                no_fitted_origin_or_time=True, actual_zero_error_claimed=False)


def assess(spec, fresh, current_binding):
    if spec['kind'] != 'passive' or current_binding != spec['restoration_binding']:
        raise ValueError('Exact passive capture and its restored core required')
    data = capture.load_capture(spec)
    windows = []
    for kind, begin, end, direction in profile.BURDEN_WINDOWS:
        axes = {}
        for axis in (1, 3):
            x = measure.window(data['samples'][axis], begin, end, 5)
            travel = float((direction if axis == 3 else -direction)*(x[-1, 1]-x[0, 1]))
            axes[str(axis)] = dict(actual_signed_travel_rad=travel,
                required_rad=8*measure.POSITION_BIN, resolved=travel >= 8*measure.POSITION_BIN,
                output_coverage=measure.output_coverage(data['output'][axis], begin, end))
        windows.append(dict(kind=kind, window=[begin, end], axes=axes,
            C_metrics=measure.reported_metrics(data['samples'][3], begin, end, direction)))
    rests = [dict(axis=axis, **measure.settled_position(data['samples'][axis], begin, end))
             for begin, end in profile.PRECONDITION_WINDOWS for axis in (1, 3)]
    b = measure.window(data['samples'][2], 0., 26., 5)
    free = bool(np.all((b[:, 1] >= profile.LOWER+profile.RESERVE)
                       & (b[:, 1] <= profile.UPPER-profile.RESERVE)))
    eligible = (data['profile_id'] == profile.PROFILE_ID and all(data['evidence'].values())
                and free and all(r['passed'] for r in rests)
                and all(v['resolved'] and v['output_coverage']['passed']
                        for w in windows for v in w['axes'].values()))
    pose = returned_pose(data, fresh)
    return dict(passed=bool(eligible and pose['passed']), baseline_eligible=bool(eligible),
        pose_return=pose, windows=windows, rests=rests, whole_trace_free=free,
        evidence=data['evidence'], loader_audit=data['loader_audit'],
        profile_id=data['profile_id'], current_binding=current_binding,
        lightness_qualified=False, matched_active_capture_pending=True,
        hardware_admission=False, source=capture.reference(__file__))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('capture', 'fresh', 'current-binding', 'output'):
        parser.add_argument('--'+name, required=True, type=Path)
    args = parser.parse_args()
    result = assess(json.loads(args.capture.read_text()), json.loads(args.fresh.read_text()),
                    capture.reference(args.current_binding))
    result.update(descriptor=capture.reference(args.capture), fresh=capture.reference(args.fresh))
    put(args.output, result)
    print(json.dumps({k: result[k] for k in ('passed', 'baseline_eligible', 'pose_return')}))
    raise SystemExit(0 if result['passed'] else 2)
