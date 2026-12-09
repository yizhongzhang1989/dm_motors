"""Finite slow-coast diagnostic trigger; does not qualify hardware or motion.

The caller must immediately enter its existing FD-first emergency cleanup.
Normal lifecycle success remains false. Offline raw/typed evidence must prove
the actual FD times, physical bounds and complete two-second joint-off tail.
"""
import math

SPEC = dict(profile='native211_slow_coast_v1', elapsed=25.446,
            issuance_window=.004, joint_off_tail=2.)


class PlannedJointStop(RuntimeError):
    pass


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def validate_config(config, private=False):
    spec = config.get('planned_coast_stop')
    if spec is None and private:
        return None  # Explicit private full-normal/neutral regression only.
    require(type(spec) is dict and spec == SPEC
            and all(type(spec[k]) is type(v) for k, v in SPEC.items()),
            'Selected slow-coast planned stop required')
    return dict(spec)


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def snapshot(proof, now):
    """Bounded pre-FD evidence, taken with all normal guards still enabled."""
    a, c = proof.a.start, proof.c26.plan_started
    require(all(finite(v) for v in (a, c, now)) and abs(a-c) <= .004,
            'Planned stop lacks bounded A/C starts')
    deadline = c+SPEC['elapsed']
    require(deadline <= now <= deadline+SPEC['issuance_window'],
            'Planned stop outside fixed issuance window')
    require(proof.armed is not None and proof.failure is None
            and proof.c26.failure is None and proof.off.failure is None
            and proof.emergency is None and proof.finished is None
            and not proof.first_fd and proof.a.fd_fence is None
            and proof.c26.fd_fence is None and proof.fresh_all(now),
            'Planned stop lacks healthy active proof')
    axes = {}
    for axis in (1, 2, 3):
        s = proof.states[axis]
        if axis in (1, 3):
            require(s['phase'] == 2 and s['status'] == 1 and s['target_active']
                    and not s['output_inhibited']
                    and s['active_source'] == proof.sources[axis],
                    'Planned stop lacks active source')
        else:
            require(s['phase'] == 0 and s['status'] == 0
                    and not s['target_active'] and not s['active_source'],
                    'Planned stop requires disabled B')
        peaks = proof.peaks[axis]
        require(all(finite(peaks[k]) and 0 <= peaks[k] <= limit for k, limit in
                    [('speed', .5), ('travel', .2), ('torque', .8), ('native', .8)]),
                'Planned stop physical peak exceeded')
        axes[str(axis)] = dict(
            phase=s['phase'], status=s['status'], active_source=s['active_source'],
            target_active=s['target_active'], output_inhibited=s['output_inhibited'],
            sample={k: proof.samples[axis][k] for k in
                    ('receive_time', 'feedback_count', 'position', 'velocity', 'torque')},
            peaks=dict(peaks), checked=proof.checked[axis],
            native_checked=proof.native_checked[axis])
        if axis in (1, 3):
            n = proof.c26.native_latest.get(axis)
            require(n is not None and finite(n['rx_steady'])
                    and 0 <= now-n['rx_steady']*1e-9 < .020,
                    'Planned stop native80 stale')
            axes[str(axis)]['native'] = {k: n[k] for k in
                ('source_id', 'observation_id', 'rx_steady', 'native_position')}
    return dict(spec=dict(SPEC), checked_at=now, deadline=deadline,
                latest_issue=deadline+SPEC['issuance_window'],
                A_start=a, C_start=c, freshness=proof.freshness_snapshot(now),
                axes=axes, normal_completion=False, hardware_qualification=False)


def trigger(proof, now, clock):
    record = snapshot(proof, now)
    issued = clock()
    require(finite(issued) and now <= issued <= record['latest_issue'],
            'Planned stop snapshot overran issuance window')
    record['triggered_at'] = issued
    return record
