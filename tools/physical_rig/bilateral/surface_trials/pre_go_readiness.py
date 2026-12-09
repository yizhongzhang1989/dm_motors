"""Read atomic worker readiness snapshots; this module has no ROS or output API."""
import json
import time
from pathlib import Path

def select_ready_proofs(directory, epoch, identities, source_sha256, now_ns=None):
    result = {}
    loaded = {}
    for role in ('monitor', 'owner'):
        path = Path(directory) / (role + '-PRE-GO.json')
        try:
            data = json.loads(path.read_text())
        except FileNotFoundError:
            return None
        loaded[role] = data
    # Sample the clock after both atomic reads, so an update during a read
    # cannot be mistaken for a future timestamp. Explicit time is for tests.
    if now_ns is None:
        now_ns = time.monotonic_ns()
    for role, data in loaded.items():
        if (data['version'] != 1 or data['role'] != role or data['epoch'] != epoch
                or data['pid'] != identities[role]['pid'] or data['source'] != source_sha256):
            raise ValueError('Readiness process/source/epoch binding changed')
        age = now_ns - data['observed_ns']
        if age < 0:
            raise ValueError('Future readiness timestamp')
        if (age >= 20000000 or not data['ready'] or not data['endpoints']
                or not 0 < data['stable_since_ns'] <= data['observed_ns'] - 50000000):
            return None
        ages = data['native_ages_ns']
        if set(ages) != {'1', '2', '3'} or not all(0 <= x < 20000000 for x in ages.values()):
            return None
        if not all(isinstance(data[key], int) and 0 <= data[key] < limit for key, limit in
                   (('B_receive_age_ns', 20000000), ('B_callback_age_ns', 20000000), ('bus_age_ns', 100000000))):
            return None
        result[role] = data
    return result
