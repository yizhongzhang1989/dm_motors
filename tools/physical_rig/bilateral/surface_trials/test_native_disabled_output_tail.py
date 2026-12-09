import copy,struct,unittest
from types import SimpleNamespace
from native_disabled_output_tail import allowed,audit,validate_request

def data():
    request=dict(client_id='source',kind=12,operation=1,duration=2.,valid_for=.05,addresses=[81],
        request_id=7,write=False,raw_values=[],token='',owner='',mode=0,data=False,value=0.,task_id=0,operation_id=0)
    rows=[dict(kind='observed_control',at=1.01,value=request),
          dict(kind='disabled_output_reply',at=1.011,value=dict(client_id='source',request_id=7,kind=12,success=True))]
    for i in range(241):
        ns=1_012_000_000+i*8_000_000
        raw=struct.unpack('<I',struct.pack('<f',1.25+i*.00001))[0]
        q=struct.unpack('<f',struct.pack('<I',raw))[0]
        rows.extend([dict(kind='TX',at=ns*1e-9,value=dict(id=2047,ns=ns,data=[3,0,51,81,0,0,0,0])),
            dict(kind='RX',at=(ns+1_000_000)*1e-9,value=dict(id=0,ns=ns+1_000_000,data=[3,0,51,81]+list(struct.pack('<I',raw)))),
            dict(kind='RX',at=ns*1e-9,value=dict(id=0,ns=ns,data=[3,127,255,127,247,255,25,25])),
            dict(kind='disabled_output81',at=(ns+2_000_000)*1e-9,value=dict(valid=True,motor_id=3,register_address=81,
                sensor='output_encoder',source_id='source',bus_epoch=99,task_id=0,device_sample_time_known=False,
                observation_epoch=3,observation_id=i+1,requested_steady=ns-1_000_000,tx_steady=ns,
                rx_steady=ns+1_000_000,completed_steady=ns+2_000_000,raw_value=raw,output_position=q))])
    return rows,dict(fd_ns=1_000_000_000,coff_ns=1_002_000_000)

class DisabledOutputTail(unittest.TestCase):
    def test_valid_independent_raw_pairs_and_timing(self):
        rows,p=data();r=audit(rows,p,'source',99)
        self.assertEqual(r['samples'],241);self.assertAlmostEqual(r['span_s'],1.92)
        self.assertEqual(r['first_reply_after_C_off_ms'],11)

    def test_request_must_be_read_only_and_finite(self):
        r=data()[0][0]['value']
        for k,v in [('kind',7),('operation',2),('duration',3.),('valid_for',.1),('addresses',[80]),
                    ('write',True),('raw_values',[4]),('token','lease'),('owner','owner'),('mode',4),('task_id',1)]:
            with self.subTest(k=k),self.assertRaises(RuntimeError):validate_request(dict(r,**{k:v}),'source')

    def test_missing_stop_and_late_request_rejected(self):
        for field,value in [('fd_ns',None),('coff_ns',None),('coff_ns',1)]:
            rows,p=data();p[field]=value
            with self.subTest(field=field,value=value),self.assertRaises(RuntimeError):audit(rows,p,'source',99)

    def test_duplicate_request_and_failed_reply_rejected(self):
        rows,p=data();rows.append(copy.deepcopy(rows[0]))
        with self.assertRaises(RuntimeError):audit(rows,p,'source',99)
        rows,p=data();rows[1]['value']['success']=False
        with self.assertRaises(RuntimeError):audit(rows,p,'source',99)

    def test_raw_query_missing_or_duplicated_rejected(self):
        for duplicate in (False,True):
            rows,p=data()
            if duplicate:rows.append(copy.deepcopy(rows[2]))
            else:rows.pop(2)
            with self.subTest(duplicate=duplicate),self.assertRaises(RuntimeError):audit(rows,p,'source',99)

    def test_source_sensor_and_float_cannot_be_substituted(self):
        for key,value in [('source_id','foreign'),('register_address',80),('output_position',4.),
                          ('device_sample_time_known',True),('bus_epoch',100),('task_id',4)]:
            rows,p=data();rows[5]['value'][key]=value
            with self.subTest(key=key),self.assertRaises(RuntimeError):audit(rows,p,'source',99)

    def test_enabled_feedback_rejected(self):
        rows,p=data();rows[4]['value']['data'][0]=19
        with self.assertRaises(RuntimeError):audit(rows,p,'source',99)

    def test_coverage_gap_and_short_span_rejected(self):
        rows,p=data();rows=[r for r in rows if r['kind']!='disabled_output81' or r['value']['observation_id']not in(50,51)]
        with self.assertRaises(RuntimeError):audit(rows,p,'source',99)
        rows,p=data();rows=[r for r in rows if r['kind']!='disabled_output81' or r['value']['observation_id']<=210]
        with self.assertRaises(RuntimeError):audit(rows,p,'source',99)

    def test_epoch_renewal_and_duplicate_metadata_rejected(self):
        rows,p=data();rows[5]['value']['observation_epoch']=4
        with self.assertRaises(RuntimeError):audit(rows,p,'source',99)
        rows,p=data();rows.append(copy.deepcopy(rows[5]))
        with self.assertRaises(RuntimeError):audit(rows,p,'source',99)

    def test_read_requires_current_C_disabled_without_control(self):
        p=SimpleNamespace(fc=900_000_000,fd=1_000_000_000,coff=1_002_000_000,maintenance=None,
                          fresh=lambda now:True,latest={3:dict(status=0)})
        s=dict(mode=4,phase=0,status=0,ready=True,feedback_fresh=True,absolute_position_valid=True,
               activity_available=True,host_fault=False,device_fault=False,output_inhibited=False,
               target_active=False,task_active=False,active_source='')
        self.assertTrue(allowed(p,s,1.01));self.assertFalse(allowed(p,s,1.2))
        for key,value in [('mode',1),('status',1),('target_active',True),('activity_available',False)]:
            with self.subTest(key=key):self.assertFalse(allowed(p,dict(s,**{key:value}),1.01))

if __name__=='__main__':unittest.main()
