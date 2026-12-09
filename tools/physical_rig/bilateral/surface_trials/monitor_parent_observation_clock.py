"""Use current observation clocks after nested work and FIFO decoding.

The prompt monitor can resolve a pending final sample during parent.tick().
That resolution advances ReleaseBinding.last_clock. Reusing the incoming
timestamp for bind_release then falsely reports a clock regression. Each FIFO
message also needs its own clock because a preceding message can advance it.
Apply only to a copy of the known prompt monitor; no I/O or deadline changes.
"""
import ast


def install(source):
    old = """        if self.terminal is not None:
            return  # No restart, re-arm, FINISH or healthy PING can undo a terminal state.
        rejected_arm = False"""
    new = """        if self.terminal is not None:
            return  # No restart, re-arm, FINISH or healthy PING can undo a terminal state.
        # tick() may advance the binding clock while resolving a final sample.
        # Validate and bind this message at the current observation time.
        now = time.monotonic()
        rejected_arm = False"""
    parser = '                        monitor.parent(json.loads(line), now)'
    fresh = """                        message = json.loads(line)
                        monitor.parent(message, time.monotonic())"""
    if source.count(old) != 1 or source.count(parser) != 2:
        raise ValueError('Expected the unmodified prompt monitor parent boundaries')
    result = source.replace(old, new, 1).replace(parser, fresh)
    ast.parse(result)
    return result
