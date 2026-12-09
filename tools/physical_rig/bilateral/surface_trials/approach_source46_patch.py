"""Build an isolated46s fixed-endpoint source from the signed26s source.

Guard arithmetic, freshness, DDS delivery and source-scoped withdrawal remain
unchanged. No source created here is qualified for hardware by this patch.
"""


def once(text, old, new):
    if text.count(old) != 1:
        raise ValueError('Expected one source fragment: '+old)
    return text.replace(old,new)


def gate(strict26):
    # Reuse the existing strictly clocked gate, which has no RELEASE command.
    text = strict26.replace('namespace unloaded_stream', 'namespace approach_stream')
    if text.count('start_ + 26.') != 3:
        raise ValueError('Unexpected fixed gate endpoint expressions')
    text = text.replace('start_ + 26.', 'start_ + 46.')
    return text


def producer(source):
    text = once(source, '#include "moving_unloaded_stream_gate.hpp"',
                '#include "approach_stream_gate.hpp"')
    text = text.replace('moving_unloaded_stream::', 'approach_stream::')
    text = once(text, 'before >= start + 26.', 'before >= start + 46.')
    text = once(text, 'plan.duration != 26.', 'plan.duration != 46.')
    text = text.replace('Fixed26 release', 'Fixed46 approach')
    text = text.replace('C-only26s plan', 'C-only46s plan')
    text = text.replace('At GO+26 the stream', 'At GO+46 the stream')
    text = text.replace('motion_triggered_unloaded26_v1', 'fixed_lower_approach46_v1')
    return text
