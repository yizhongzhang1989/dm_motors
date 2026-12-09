"""Private source-loop timing. Fixed memory; no publication or motor interface."""
import time
from monitor_runtime_trace import IntRing, RuntimeTrace


class SourceLoopTrace(RuntimeTrace):
    LABELS = {1: 'pump', 2: 'guard', 3: 'sleep', 4: 'witness_policy',
              5: 'pair_prepare', 6: 'publish', 7: 'guard_files',
              8: 'guard_liveness', 9: 'guard_bus_legacy', 10: 'loop_interval',
              11: 'guard_axes', 12: 'guard_active'}

    def __init__(self, wall=time.monotonic_ns, cpu=time.thread_time_ns,
                 capacity=8192):
        super().__init__(wall, cpu, stage_capacity=capacity, feedback_capacity=1)
        self.decisions = IntRing(2048, 4)

    def decision(self, sequence, due_ns, observed_ns):
        if self.frozen or self.fault is not None:
            return
        try:
            if not all(type(v) is int and v >= 0 for v in (sequence, due_ns, observed_ns)):
                raise ValueError('Nonnegative integer decision metadata required')
            self.decisions.append((sequence, due_ns, observed_ns, self.cpu()))
            if observed_ns-due_ns > 500000:
                # Preserve the causal pre-decision window without copying it
                # or stopping the unchanged source/guardian control flow.
                self.freeze('first decision later than500us', observed_ns*1e-9)
        except BaseException as error:
            self.fail(error)

    def report(self):
        value = super().report()
        value.update(decision_columns=['sequence', 'due_ns', 'observed_ns', 'thread_cpu_ns'],
                     decisions=self.decisions.report(),
                     scope='Private-only source-loop diagnostic, frozen at first decision later than500us or original STOP. '
                           'Wall and per-thread CPU times do not identify a scheduler event by themselves. '
                           'Sleep calls request at most100us; all original timing/physical checks remain. '
                           'Instrumentation overhead is descriptive and cannot establish a real-time bound.')
        value['fixed_storage_bytes'] += len(self.decisions.values)*self.decisions.values.itemsize
        return value
