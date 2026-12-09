"""Prepared matched moving-coast guard; no I/O or hardware admission.

The runtime caller owns current independent proofs and the FD-first stop path.
Every exception remains a fault; no timed normal completion is supplied here.
"""
from dataclasses import asdict
import math
from ac_planned_coast_stop import PlannedJointStop, finite, require
from ac_moving_coast_policy import FIRST_ELAPSED, LAST_ELAPSED, HISTORY_NS
from ac_moving_coast_schedule import Schedule
from ac_moving_coast_matches import Matches

SPEC = dict(profile='native214_D128_matched_moving_coast_v1', first_elapsed=23.4,
            elapsed=25.446, period=.002, poll_phase=0.,
            issuance_window=.004, joint_off_tail=2.)


def ns(seconds):
    require(finite(seconds) and seconds >= 0, 'Invalid monotonic seconds')
    return round(seconds*1e9)


def validate_config(config, private=False):
    spec = config.get('planned_coast_stop')
    if spec is None and private:
        return None  # Explicit private legacy-normal regression only.
    require(type(spec) is dict and spec == SPEC and
            all(type(spec[k]) is type(v) for k,v in SPEC.items()),
            'Selected matched moving-coast stop required')
    return dict(SPEC)


class MovingGuard:
    def __init__(self, go, identities):
        self.go = ns(go)
        self.schedule = Schedule(self.go)
        self.matches = Matches(identities, self.go+FIRST_ELAPSED-HISTORY_NS)
        self.observations = []
        self.polls = []

    def _offer(self, axis, sample):
        self.schedule.offer(axis, sample, sample.delivered)
        self.observations.append(dict(axis=axis, **asdict(sample)))
        require(len(self.observations) <= 5000, 'Moving observation log capacity')

    def raw(self, frame, now):
        for axis, sample in self.matches.compact(frame, ns(now)):
            self._offer(axis, sample)

    def feedback(self, axis, row, now):
        for axis, sample in self.matches.feedback(axis, row, ns(now)):
            self._offer(axis, sample)

    def poll(self, now, healthy):
        self.matches.expire(ns(now))
        before = self.schedule.evaluations
        result = self.schedule.poll(ns(now), healthy)
        if self.schedule.evaluations != before:
            self.polls.append(dict(observed_ns=ns(now), evaluations_before=before,
                                  evaluations_after=self.schedule.evaluations,
                                  decision=None if result is None else asdict(result)))
        return result

    def report(self):
        return dict(go_ns=self.go, observations=list(self.observations), polls=list(self.polls),
                    matched_counts=dict(self.matches.matched), match_failure=self.matches.failure,
                    schedule_failure=self.schedule.failure, hardware_qualification=False)

    def trigger(self, proof, now, clock):
        require(ns(proof.c26.plan_started) == self.go, 'Moving guard start changed')
        scheduled = self.schedule.check_issue(ns(now))
        record = snapshot(proof, now, scheduled)
        issued = clock()
        require(finite(issued) and now <= issued, 'Snapshot issuance clock invalid')
        self.schedule.check_issue(ns(issued))
        record['triggered_at'] = issued
        record['matched_counts'] = dict(self.matches.matched)
        return record


def snapshot(proof, now, scheduled):
    """Bounded pre-FD evidence, taken with all normal guards still enabled."""
    a, c = proof.a.start, proof.c26.plan_started
    require(all(finite(v) for v in (a, c, now)) and abs(a-c) <= .004,
            'Planned stop lacks bounded A/C starts')
    deadline = scheduled.decision.at*1e-9
    require(round(c*1e9)+FIRST_ELAPSED <= scheduled.decision.at <= round(c*1e9)+LAST_ELAPSED,
            'Decision outside selected moving window')
    require(deadline <= now <= scheduled.latest_issue*1e-9,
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
                latest_issue=scheduled.latest_issue*1e-9,
                motion=asdict(scheduled),
                A_start=a, C_start=c, freshness=proof.freshness_snapshot(now),
                axes=axes, normal_completion=False, hardware_qualification=False)
