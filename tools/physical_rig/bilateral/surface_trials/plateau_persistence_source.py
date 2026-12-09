"""Create a separately selected finite B plateau-persistence diagnostic.

The 400 ms plateau becomes an observation. Existing 2 s no-progress,
100 mrad displacement, 6 s duration and all physical/source/stop guards stay.
This changes the experiment's early termination; it does not requalify old runs.
"""
from source_priority import replace_once


PARENT_SHA = '3a22adbc684b72531a9eb547d2c3089433969bff5cb0ee50910e3638bec9f9ec'


def transform(source):
    import hashlib
    assert hashlib.sha256(source.encode()).hexdigest() == PARENT_SHA
    s = replace_once(source, 'FINITE_CONTRACT = dict(duration=6.,',
        "FINITE_CONTRACT = dict(plateau_policy='observe_until_existing_bounds', duration=6.,")
    s = replace_once(s, 'hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), SOURCE_PARENT_SHA256,',
        "hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), '" + PARENT_SHA + "', SOURCE_PARENT_SHA256,")
    s = replace_once(s, '        self.plateau = None\n        self.decision = None',
        '        self.plateau = None\n        self.plateau_notices = []\n'
        '        self.last_notice_start = None\n        self.decision = None')
    s = replace_once(s,
        "            if received - self.plateau['start'] >= FINITE_CONTRACT['plateau_duration']:\n"
        "                self.decision = dict(kind='plateau_candidate', received=received, host_time=now,\n"
        "                    position=position, feedback_count=count, plateau=dict(self.plateau), physical_contact_proven=False)",
        "            if received - self.plateau['start'] >= FINITE_CONTRACT['plateau_duration'] and \\\n"
        "                    self.last_notice_start != self.plateau['start']:\n"
        "                self.last_notice_start = self.plateau['start']\n"
        "                self.plateau_notices.append(dict(kind='plateau_observation', received=received, host_time=now,\n"
        "                    position=position, feedback_count=count, plateau=dict(self.plateau), physical_contact_proven=False))")
    s = replace_once(s, '            last_progress_at=self.progress_at, decision=self.decision, failure=self.failure,',
        '            plateau_notices=list(self.plateau_notices),\n'
        '            last_progress_at=self.progress_at, decision=self.decision, failure=self.failure,')
    return s
