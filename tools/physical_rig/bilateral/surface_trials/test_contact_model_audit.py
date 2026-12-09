"""Tamper checks against a completed variable-end simulation, no motor I/O."""
import csv
import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

from contact_model_audit import audit, ZERO, FD, is_query

CASE = Path(sys.argv.pop(1))


class AuditTampering(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.case = Path(self.temp.name)
        for name in ('case.json','trace.csv.events.csv','trace.csv.rx.csv',
                     'trace.csv.motion.csv','trace.csv.ac-contact-summary.json'):
            shutil.copy2(CASE/name,self.case/name)

    def tearDown(self):
        self.temp.cleanup()

    def csv_edit(self,name,fn):
        path = self.case/name
        with path.open() as f:
            reader = csv.DictReader(f);fields=reader.fieldnames;rows=list(reader)
        fn(rows)
        with path.open('w') as f:
            writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(rows)

    def rejected(self):
        with self.assertRaises(AssertionError):audit(self.case)

    def test_false_event_clock(self):
        p=self.case/'trace.csv.ac-contact-summary.json';d=json.loads(p.read_text())
        d['moving_contact']['event']['host_time'] += .001;p.write_text(json.dumps(d));self.rejected()

    def test_false_motion_position(self):
        def edit(rows):rows[0]['position']=str(float(rows[0]['position'])+.001)
        self.csv_edit('trace.csv.motion.csv',edit);self.rejected()

    def test_inactive_C_cannot_supply_motion(self):
        def edit(rows):
            for r in rows:
                if r['axis']=='3':r['target_active']='0'
        self.csv_edit('trace.csv.motion.csv',edit);self.rejected()

    def test_lost_raw_feedback(self):
        self.csv_edit('trace.csv.rx.csv',lambda rows:rows.pop(1000));self.rejected()

    def test_duplicated_raw_feedback(self):
        self.csv_edit('trace.csv.rx.csv',lambda rows:rows.insert(1000,dict(rows[1000])));self.rejected()

    def test_shifted_observer_clock(self):
        def edit(rows):rows[1000]['host_time']=str(float(rows[1000]['host_time'])+.001)
        self.csv_edit('trace.csv.motion.csv',edit);self.rejected()

    def test_altered_C_plan_packet(self):
        def edit(rows):
            r=next(r for r in rows if r['axis']=='3' and int(r['send_tick'])>32000 and r['command_hex']!=ZERO)
            b=bytearray.fromhex(r['command_hex']);b[-1]^=1;r['command_hex']=b.hex()
        self.csv_edit('trace.csv.events.csv',edit);self.rejected()

    def test_nonzero_return_during_neutral(self):
        def edit(rows):
            neutral=[r for r in rows if r['axis']=='3' and int(r['send_tick'])>32000 and r['command_hex']==ZERO]
            neutral[2]['command_hex']='7fff7ff000000800'
        self.csv_edit('trace.csv.events.csv',edit);self.rejected()

    def test_FD_removed(self):
        def edit(rows):
            r=next(r for r in rows if r['axis']=='3' and r['command_hex']==FD);r['command_hex']=ZERO
        self.csv_edit('trace.csv.events.csv',edit);self.rejected()

    def test_unobserved_MIT_at_tail(self):
        def edit(rows):
            assert is_query(rows[-1]['command_hex'],int(rows[-1]['axis']))
            rows[-1]['command_hex']=ZERO
        self.csv_edit('trace.csv.events.csv',edit);self.rejected()


if __name__ == '__main__':unittest.main()
