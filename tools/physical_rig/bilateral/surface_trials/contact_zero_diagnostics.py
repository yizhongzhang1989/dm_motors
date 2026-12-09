"""Preserve a rejected zero candidate's own clocks in the failure report only."""
import copy


def derive(base):
    class ZeroDiagnosticProof(base):
        def report(self):
            result=super().report()
            if self.failure is not None:
                result['failed_zero_candidate']=copy.deepcopy(self.zero_candidate)
            return result
    return ZeroDiagnosticProof
