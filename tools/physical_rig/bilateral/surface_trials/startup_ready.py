"""Announce ACTIVE only after the monitor can admit the existing BEGIN gate.

Keep the original ACTIVE clock and all BEGIN/heartbeat deadlines. This removes
the race between controller-state delivery and the first checked A/B feedback.
"""
from source_priority import replace_once


def install(source):
    old = '''        if self.terminal is None and self.active_since is not None and not self.active_event_emitted and \\
                self.maintenance.closed() and self.bus is not None and not self.bus['maintenance_owner']:'''
    new = '''        if self.terminal is None and self.active_since is not None and not self.active_event_emitted and \\
                self.armed_at is not None and self.begin_at is None and self.fresh_all(now) and \\
                self.maintenance.closed() and self.bus is not None and not self.bus['maintenance_owner'] and \\
                self.controller['phase']==3 and now-self.active_since<=HEARTBEAT and all(
                    self.native_checked[a]>0 and self.applied_sequence[a] is not None and
                    self.feedbacks[a]['target_active'] for a in (1,2)):'''
    source = replace_once(source, old, new)
    marker = '    def tx(self, frame, now):\n        self.final_samples.record_tx(frame,now)'
    source = replace_once(source, marker,
        '        self.emit_active_if_ready(now)\n\n' + marker)
    return source
