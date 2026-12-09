"""Run beside the isolated delayed auditor; reuse raw mutations plus delay lies."""
import json
import unittest

from test_contact_model_audit import AuditTampering


def wrong_delay(self,value):
    p=self.case/'trace.csv.ac-contact-summary.json'
    d=json.loads(p.read_text());assert d['moving_dispatch_delay_ms']==2
    d['moving_dispatch_delay_ms']=value;p.write_text(json.dumps(d));self.rejected()


# Extend the existing class without running an inherited duplicate test suite.
AuditTampering.test_delay_declared_zero=lambda self:wrong_delay(self,0)
AuditTampering.test_delay_declared_one=lambda self:wrong_delay(self,1)
AuditTampering.test_delay_declared_three=lambda self:wrong_delay(self,3)

if __name__=='__main__':unittest.main()
