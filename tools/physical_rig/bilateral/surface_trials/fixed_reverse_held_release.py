"""Fixed 26 s withdrawal after reverse C loading, with no motion or contact qualification claim.

Compatible with the proven producer's fixed endpoint. All raw zero, source ACK,
100 ms neutral, FD and independent stop proofs remain in the C proof caller.
"""
import copy
from unloaded_moving_release import Observation, Trigger, finite, AUDITED_WINDOWS

PROTOCOL = 'fixed_negative_contact_hold26_v1'
FACE = 'lower_contact_hold'
LIMIT, DEADLINE = 26., .004


class Witness:
    def __init__(self, go_time):
        self.detector = Trigger(go_time, direction_c=-1, windows=AUDITED_WINDOWS)

    def observe(self, observation, *, select_event=True):
        # Validate the observation stream without turning stick-slip during a
        # held-contact trial into a different, moving-release endpoint.
        if type(select_event) is not bool:
            raise ValueError('Explicit boolean selection flag required')
        return self.detector.observe(observation, select_event=False)


class ReleaseBinding:
    def __init__(self, go_time, face=FACE, *, direction_c=-1, windows=AUDITED_WINDOWS):
        if face != FACE or type(direction_c) is not int or direction_c != -1 or windows != AUDITED_WINDOWS:
            raise ValueError('Explicit negative-direction held-input binding required')
        self.witness = Witness(go_time)
        self.go_time = self.last_clock = go_time
        self.proposal = self.proposal_arrival = self.verified = None
        self.first_transition = self.failure = None
        self.fallback = False

    @property
    def event_time(self):
        return self.go_time+LIMIT if self.fallback else None

    @property
    def plan_end(self):
        return self.go_time+LIMIT

    def fail(self, message):
        self.failure = self.failure or message
        raise ValueError(self.failure)

    def tick(self, now):
        if self.failure:
            raise ValueError(self.failure)
        if not finite(now) or now < self.last_clock:
            self.fail('Invalid held release binding clock')
        self.last_clock = now
        if now >= self.plan_end:
            self.fallback = True
            self.verified = dict(protocol=PROTOCOL, motion_witness=False,
                contact_witness=False, started=self.go_time, endpoint=self.plan_end,
                scope='Clock endpoint only; contact and physical recovery require independent evidence')
            if now > self.plan_end+DEADLINE and self.first_transition is None:
                self.fail('No source transition by fixed endpoint+4ms')
        return self.verified

    def transition(self, now):
        self.tick(now)
        if self.first_transition is None:
            if not self.plan_end <= now <= self.plan_end+DEADLINE:
                self.fail('Source transition outside fixed held endpoint+4ms')
            self.first_transition = now

    def propose(self, event, now):
        self.fail('Motion-triggered release forbidden in held-input trial')

    def report(self):
        return copy.deepcopy(dict(protocol=PROTOCOL, proposal=None, proposal_arrival=None,
            verified=self.verified, first_transition=self.first_transition,
            event_time=self.event_time, fallback=self.fallback, failure=self.failure))
