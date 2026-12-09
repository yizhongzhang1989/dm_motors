"""Adversarial checks for independent pre-ARM message delivery receipts."""
import copy
import unittest
from passive_control_delivery import DeliveryWitness,validate_receipt,probe_source,establish

SOURCE=probe_source('unloaded_component_1666')

def row(axis):
 return dict(client_id=SOURCE,request_id=10**9+axis,kind=4,valid_for=.3,operation=0,
             write=False,addresses=[],raw_values=[],source_stamp_ns=100_000_000_000,
             source_now_ns=100_001_000_000)


class DeliveryTests(unittest.TestCase):
 def complete(self):
  w=DeliveryWitness(SOURCE)
  for a in (1,2,3):
   w.observe(a,row(a),100.001)
   w.reply(a,dict(row(a),success=True,ready=True,source_stamp_ns=100_000_500_000),100.0015)
  return w,w.receipt(100.002)

 def test_partial_callback_set_never_ready(self):
  w=DeliveryWitness(SOURCE);w.observe(1,row(1),100.001)
  self.assertIsNone(w.receipt(100.002))

 def test_requests_without_replies_cannot_qualify(self):
  w=DeliveryWitness(SOURCE)
  for a in (1,2,3):w.observe(a,row(a),100.001)
  self.assertIsNone(w.receipt(100.002))

 def test_reply_first_requires_the_actual_matching_request(self):
  w=DeliveryWitness(SOURCE)
  for a in (1,2,3):w.reply(a,dict(row(a),success=True,ready=True,source_stamp_ns=100_000_500_000),100.001)
  self.assertIsNone(w.receipt(100.002))
  for a in (1,2,3):w.observe(a,row(a),100.002)
  self.assertIsNotNone(w.receipt(100.003))
  bad=DeliveryWitness(SOURCE)
  bad.observe(1,row(1),100.001)
  with self.assertRaises(ValueError):bad.reply(1,dict(row(1),success=True,ready=True,source_stamp_ns=99_999_999_999),100.002)
  for key,value in [('success',False),('ready',False),('request_id',10**9+2),('client_id','foreign'),('kind',2)]:
   r=dict(row(1),success=True,ready=True);r[key]=value
   with self.subTest(key=key),self.assertRaises(ValueError):DeliveryWitness(SOURCE).reply(1,r,100.001)

 def test_source_identity_axis_and_readonly_envelope(self):
  for key,value in [('client_id','another_valid_source_1666'),('request_id',10**9+10),('request_id',10**9+2),('request_id',True),('kind',2),('valid_for',.5),('operation',1),('write',True),('addresses',[81]),('raw_values',[0])]:
   with self.subTest(key=key,value=value),self.assertRaises(ValueError):
    r=row(1);r[key]=value;DeliveryWitness(SOURCE).observe(1,r,100.001)

 def test_late_future_and_duplicate_callbacks_rejected(self):
  for stamp in [99_000_000_000,100_002_000_000]:
   with self.subTest(stamp=stamp),self.assertRaises(ValueError):
    r=row(1);r['source_stamp_ns']=stamp;DeliveryWitness(SOURCE).observe(1,r,100.001)
  w=DeliveryWitness(SOURCE);w.observe(1,row(1),100.001)
  with self.assertRaises(ValueError):w.observe(1,row(1),100.002)

 def test_actual_sent_id_stamp_and_observation_required(self):
  w,receipt=self.complete();sent=[dict(axis=a,request_id=10**9+a,source_stamp_ns=100_000_000_000,sent=100.0001)for a in (1,2,3)]
  self.assertTrue(validate_receipt(receipt,SOURCE,sent,100.003))
  for edit in [lambda r:r['seen']['1'].update(request_id=10**9+4),lambda r:r['seen']['1'].update(source_stamp_ns=100_000_000_001),lambda r:r['seen']['1'].update(observed=99.),lambda r:r['seen']['1'].update(published=float('nan')),lambda r:r.update(source='wrong')]:
   r=copy.deepcopy(receipt);edit(r)
   with self.assertRaises(ValueError):validate_receipt(r,SOURCE,sent,100.003)
  with self.assertRaises(ValueError):validate_receipt(receipt,SOURCE,sent,101.6)
  self.assertEqual(w.receipt(101.6),receipt)
  with self.assertRaises(ValueError):validate_receipt(w.receipt(101.6),SOURCE,sent,101.6)

 def test_later_discovery_needs_new_messages_not_stale_replay(self):
  t=[100.];queries=[];pending=[]
  witnesses={role:DeliveryWitness(SOURCE)for role in ('parent','monitor','recorder')}
  def publish(a):
   q=dict(axis=a,request_id=10**9+len(queries)+1,source=SOURCE,
          source_stamp_ns=round(t[0]*1e9),sent=t[0])
   queries.append(q);pending.append(q);return q
  def pump():
   t[0]+=.001
   while pending:
    q=pending.pop(0);a=q['axis'];r=dict(row(a),request_id=q['request_id'],
      source_stamp_ns=q['source_stamp_ns'],source_now_ns=round(t[0]*1e9))
    for role,w in witnesses.items():
     # Discovery completes later in wall time, independent of retry count.
     if role=='recorder'and t[0]<100.7:continue
     w.observe(a,r,t[0]);w.reply(a,dict(r,success=True,ready=True,
       source_stamp_ns=q['source_stamp_ns']+500_000),t[0])
  result=establish(source=SOURCE,publish=publish,pump=pump,
    own_receipt=witnesses['parent'].receipt,
    peer_receipts=lambda:{r:witnesses[r].receipt(t[0])for r in ('monitor','recorder')},
    deadline=105.,clock=lambda:t[0])
  self.assertEqual(result['batches'],3)
  self.assertGreater(result['finished']-result['started'],1.)
  self.assertLess(result['finished']-result['started'],1.01)
  self.assertEqual(result['receipts']['recorder']['seen']['2']['request_id'],10**9+8)
  # Extending discovery does not extend incoming message freshness.
  stale=dict(row(1),source_now_ns=100_301_000_000)
  with self.assertRaises(ValueError):DeliveryWitness(SOURCE).observe(1,stale,100.301)
  with self.assertRaises(ValueError):DeliveryWitness(SOURCE).reply(1,
    dict(stale,success=True,ready=True),100.301)

 def test_missing_observer_is_not_replaced_by_parent(self):
  t=[100.];sent=[];queries=[]
  def publish(a):
   r=dict(axis=a,request_id=10**9+len(queries)+1,source=SOURCE,source_stamp_ns=100_000_000_000,sent=t[0]);queries.append(r);return r
  def pump():t[0]+=.001
  with self.assertRaisesRegex(ValueError,'fixed'):
   establish(source=SOURCE,publish=publish,pump=pump,own_receipt=lambda n:None,
             peer_receipts=lambda:dict(monitor=None,recorder=None),deadline=105.,clock=lambda:t[0])
  self.assertEqual(len(queries),9)
  self.assertLessEqual(t[0]-100.,1.501)

 def test_existing_shorter_startup_deadline_remains_binding(self):
  t=[100.];queries=[]
  def publish(a):
   r=dict(axis=a,request_id=10**9+len(queries)+1,source=SOURCE,source_stamp_ns=100_000_000_000,sent=t[0]);queries.append(r);return r
  def pump():t[0]+=.001
  with self.assertRaisesRegex(ValueError,'fixed'):
   establish(source=SOURCE,publish=publish,pump=pump,own_receipt=lambda n:None,
             peer_receipts=lambda:dict(monitor=None,recorder=None),deadline=100.02,clock=lambda:t[0])
  self.assertEqual(len(queries),3)
  self.assertLess(t[0],100.022)

 def test_expired_startup_sends_nothing(self):
  with self.assertRaisesRegex(ValueError,'expired'):
   establish(source=SOURCE,publish=lambda a:self.fail('Expired query'),pump=lambda:None,
             own_receipt=lambda n:None,peer_receipts=lambda:{},deadline=99.,clock=lambda:100.)


if __name__=='__main__':unittest.main()
