import unittest

from contact_zero_diagnostics import derive


class Base:
    def __init__(self):self.failure=None;self.zero_candidate=None;self.calls=0
    def report(self):self.calls+=1;return {'failure':self.failure}
    def wire(self,*args):raise AssertionError('Reporting must not observe wire')
    def tick(self,*args):raise AssertionError('Reporting must not advance proof')


class ZeroDiagnosticTest(unittest.TestCase):
    def test_healthy_report_unchanged(self):
        p=derive(Base)();self.assertEqual(p.report(),{'failure':None});self.assertEqual(p.calls,1)

    def test_late_candidate_clock_is_retained_without_mutation(self):
        p=derive(Base)();p.failure='Actual first C zero outside event+4ms evidence bound'
        p.zero_candidate={'time':100.003,'observed_at':100.0041,'data_hex':'7fff7ff0000007ff'}
        report=p.report();self.assertEqual(report['failed_zero_candidate'],p.zero_candidate)
        report['failed_zero_candidate']['time']=0.;self.assertEqual(p.zero_candidate['time'],100.003)
        self.assertEqual(p.failure,report['failure']);self.assertEqual(p.calls,1)

    def test_missing_candidate_remains_missing(self):
        p=derive(Base)();p.failure='No zero evidence';self.assertIsNone(p.report()['failed_zero_candidate'])

    def test_only_report_is_overridden(self):
        cls=derive(Base);self.assertEqual(set(cls.__dict__)-{'__module__','__doc__'}, {'report'})


if __name__=='__main__':unittest.main()
