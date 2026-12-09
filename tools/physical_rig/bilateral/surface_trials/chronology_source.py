"""Install the exact final-sample proof into a copied large-free supervisor."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    helper=Path(__file__).with_name('final_chronology.py').read_text()
    source=replace_once(source,'def finite(value):',helper+'\n\ndef finite(value):')
    source=replace_once(source,'        self.wire = {a: deque(maxlen=4096) for a in AXES}',
        "        self.final_samples=FinalSampleChronology(self.expected[3]['identity'])\n"
        '        self.wire = {a: deque(maxlen=4096) for a in AXES}')
    begin=source.index('        elif self.begin_at is not None and self.terminal is None and (axis in (1, 2) or')
    end=source.index('        stamp, actual = latest_at_or_before(',begin)
    source=source[:begin]+'''        elif self.begin_at is not None and self.terminal is None and (axis in (1,2) or
                self.c26.plan_started is not None and self.c26.plan_started<=row['receive_time']<self.c26.plan_started+26.):
            if axis!=3 or self.final_samples.accept(self.c26,row,now,self.applied_sequence[3])=='stop':
                self.stop('Active target host metadata lacks sampled-wire withdrawal proof on axis '+str(axis),now,
                          feedback_receive_time=row['receive_time'],feedback_count=row['feedback_count'],
                          applied=row['applied_target_sequence'],plan_started=self.c26.plan_started)
'''+source[end:]
    source=replace_once(source,'    def tx(self, frame, now):\n        self.off.wire(frame)',
        '    def tx(self, frame, now):\n        self.final_samples.record_tx(frame,now)\n        self.off.wire(frame)')
    source=replace_once(source,'    def rx(self, frame, now):\n        self.off.compact_rx(frame)',
        '    def rx(self, frame, now):\n        self.final_samples.record_rx(frame,now)\n        self.off.compact_rx(frame)')
    begin=source.index('        neutral_status = resolve_final_witness(')
    end=source.index('        if now-self.started >= PROCESS_MAX:',begin)
    source=source[:begin]+'''        if self.final_samples.resolve(self.c26,now)=='stop':
            self.stop('Final sampled-wire withdrawal proof missing at original 4ms deadline',now)
            return
'''+source[end:]
    source=replace_once(source,"return dict(type='RESULT',success=self.completed_window",
        "return dict(final_sample_chronology=self.final_samples.report(),type='RESULT',success=self.completed_window")
    return source
