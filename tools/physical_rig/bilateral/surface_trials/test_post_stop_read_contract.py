import unittest
from post_stop_read_contract import validate_request


class ContractTest(unittest.TestCase):
    def row(self):
        return dict(client_id='reader',kind=12,operation=1,duration=2.1,addresses=[80],valid_for=.05,request_id=1,
                    write=False,raw_values=[],token='',owner='',mode=0,data=False,value=0.,task_id=0,operation_id=0)

    def test_only_after_emergency(self):
        self.assertTrue(validate_request(1,self.row(),'reader',1.))
        with self.assertRaises(ValueError):validate_request(1,self.row(),'reader',None)

    def test_no_B_or_other_source(self):
        for axis,source in [(2,'reader'),(1,'other'),(3,'')]:
            with self.subTest(axis=axis,source=source),self.assertRaises(ValueError):validate_request(axis,self.row(),source,1.)

    def test_no_operations_or_unbounded_read(self):
        for k,v in [('kind',2),('operation',2),('duration',2.2),('addresses',[81]),('valid_for',.1),('request_id',21)]:
            row=self.row();row[k]=v
            with self.subTest(field=k),self.assertRaises(ValueError):validate_request(3,row,'reader',1.)

    def test_no_write_or_other_payload(self):
        for k,v in [('write',True),('raw_values',[1]),('token','x'),('owner','x'),('mode',1),('data',True),('value',1.),('task_id',1),('operation_id',1)]:
            row=self.row();row[k]=v
            with self.subTest(field=k),self.assertRaises(ValueError):validate_request(1,row,'reader',1.)


if __name__=='__main__':unittest.main()
