"""Check the current child state at the handoff to a motion supervisor."""


def require_live_witness(witness):
    witness.drain()
    if (witness.process.poll() is not None or witness.eof or
            any(row['type'] == 'DONE' for row in witness.rows)):
        raise RuntimeError('Completion witness ended before parent launch')
    if not any(row['type'] == 'READY' for row in witness.rows):
        raise RuntimeError('Completion witness is not ready for parent launch')
