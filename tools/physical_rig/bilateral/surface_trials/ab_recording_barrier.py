"""One fixed, read-only recording qualification before a bilateral START."""
import copy
import time

from ac_recorder_arm import validate_ack


def qualify_recording(recorder, wait, clock=time.monotonic):
    """Use the parent's guarded pump and retain all rejected recording evidence."""
    sent = clock()
    if any(row.get('type') in ('ARM_RECORDING_QUALIFIED', 'ARM_RECORDING_REJECTED')
           for row in recorder.rows):
        raise ValueError('Recording qualification was already consumed')
    recorder.send('QUALIFY ' + repr(sent) + '\n')

    def received():
        replies = [row for row in recorder.rows
                   if row.get('type') in ('ARM_RECORDING_QUALIFIED', 'ARM_RECORDING_REJECTED')]
        if len(replies) > 1:
            raise ValueError('Duplicate recording qualification reply')
        if not replies:
            return False
        if replies[0]['type'] == 'ARM_RECORDING_REJECTED':
            raise ValueError('Recorder refused START: ' + repr(replies[0]))
        validate_ack(replies[0], sent, clock())
        return True

    wait(received, sent + .2)
    if not received():
        raise ValueError('Recording qualification missing after wait')
    ack = next(row for row in recorder.rows if row.get('type') == 'ARM_RECORDING_QUALIFIED')
    return copy.deepcopy(ack)
