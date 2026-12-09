"""Fixed 26-second passive reference endpoint, with either bound direction.

This proves a clock boundary only. It cannot select a motion-triggered release
or qualify contact, hand force, active bilateral recovery, or hardware STOP.
The caller retains independent source, zero, endpoint and disabled proofs.
"""
import copy

from unloaded_moving_release import Observation, Trigger, finite, AUDITED_WINDOWS
from withdrawal_evidence_roles import validate_evidence_deadline

PROTOCOL = 'fixed_passive_reference26_v1'
FACE = 'passive_reference26'
LIMIT = 26.


class Witness:
    def __init__(self, go_time, direction_c):
        self.detector = Trigger(go_time, direction_c=direction_c,
                                windows=AUDITED_WINDOWS)

    def observe(self, observation, *, select_event=False):
        if select_event is not False:
            raise ValueError('Passive reference cannot select a motion event')
        return self.detector.observe(observation, select_event=False)


class ReleaseBinding:
    def __init__(self, go_time, face=FACE, *, direction_c,
                 windows=AUDITED_WINDOWS, evidence_deadline=.004):
        if (face != FACE or type(direction_c) is not int
                or direction_c not in (-1, 1) or windows != AUDITED_WINDOWS):
            raise ValueError('Explicit passive protocol and bound direction required')
        self.evidence_deadline = validate_evidence_deadline(evidence_deadline)
        self.witness = Witness(go_time, direction_c)
        self.direction_c = direction_c
        self.go_time = self.last_clock = go_time
        self.proposal = self.proposal_arrival = self.verified = None
        self.first_transition = self.failure = None
        self.fallback = False

    @property
    def event_time(self):
        return self.go_time + LIMIT if self.fallback else None

    @property
    def plan_end(self):
        return self.go_time + LIMIT

    def fail(self, message):
        self.failure = self.failure or message
        raise ValueError(self.failure)

    def tick(self, now):
        if self.failure:
            raise ValueError(self.failure)
        if not finite(now) or now < self.last_clock:
            self.fail('Invalid passive release binding clock')
        self.last_clock = now
        if now >= self.plan_end:
            self.fallback = True
            self.verified = dict(
                protocol=PROTOCOL, motion_witness=False, contact_witness=False,
                direction_c=self.direction_c, started=self.go_time,
                endpoint=self.plan_end, scope='Clock endpoint only')
            if now > self.plan_end + self.evidence_deadline and self.first_transition is None:
                self.fail('No source transition by fixed passive endpoint deadline')
        return self.verified

    def transition(self, now):
        self.tick(now)
        if self.first_transition is None:
            if not self.plan_end <= now <= self.plan_end + self.evidence_deadline:
                self.fail('Source transition outside fixed passive endpoint deadline')
            self.first_transition = now

    def propose(self, event, now):
        self.fail('Motion-triggered release forbidden in passive reference')

    def report(self):
        return copy.deepcopy(dict(
            protocol=PROTOCOL, direction_c=self.direction_c,
            proposal=None, proposal_arrival=None, verified=self.verified,
            first_transition=self.first_transition, event_time=self.event_time,
            fallback=self.fallback, failure=self.failure))
