from pathlib import Path
import copy,json,unittest,tempfile,sys
T=Path('/home/robot/Documents/dm_motors/tools/physical_rig/bilateral/surface_trials');sys.path.insert(0,str(T))
from build_unloaded_runtime import reference as ref
from unloaded_runtime_context import validate_controller,SHARED_FREE_CONTROLLER_SHA,PROGRAM_HASHES
from selected_controller_replay import validate,for_build
W=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact')
class BindingTests(unittest.TestCase):
 def setUp(self):
  self.old=json.loads((W/'session1674-bounded-contact-parameter-scope001/INSTALLATION.json').read_text())
  q=W/'session1681-shared-free-allocation001';self.new=dict(self.old,controller=ref(q/'candidate/build/bilateral_control_node'),node_source=ref(q/'candidate/src/bilateral_control_node.cpp'),node_software=ref(q/'NODE-SOFTWARE.json'))
  self.old_replay=ref(W/'session1587-positive-P82-interval-cycle001/ACTUAL-REPLAY-CONSUMER001.json');self.new_replay=ref(W/'session1682-shared-allocation-integration001/ACTUAL-REPLAY-CONSUMER.json')
 def test_original_and_shared(self):
  for bundle,consumer in [(self.old,self.old_replay),(self.new,self.new_replay)]:
   digest=validate_controller(bundle);self.assertTrue(validate(digest,consumer)['passed'])
 def test_source_swap(self):
  for current,wrong in [(self.old,self.new),(self.new,self.old)]:
   with self.assertRaisesRegex(ValueError,'controller/source/software'):
    validate_controller(dict(current,node_source=wrong['node_source']))
 def test_software_swap(self):
  with self.assertRaisesRegex(ValueError,'controller/source/software'):
   validate_controller(dict(self.new,node_software=self.old['node_software']))
 def test_unknown_binary(self):
  with self.assertRaisesRegex(ValueError,'controller/source/software'):
   validate_controller(dict(self.new,controller=self.new['node_source']))
 def test_replay_swap(self):
  for digest,consumer in [(SHARED_FREE_CONTROLLER_SHA,self.old_replay),(PROGRAM_HASHES['controller'],self.new_replay)]:
   with self.assertRaisesRegex(ValueError,'controller/replay'):validate(digest,consumer)
 def test_wrong_build_controller(self):
  with self.assertRaisesRegex(ValueError,'another controller'):for_build({},W,SHARED_FREE_CONTROLLER_SHA)
 def test_rehashed_consumer_rejected(self):
  with tempfile.TemporaryDirectory() as tmp:
   d=json.loads(Path(self.new_replay['path']).read_text());d['baseline_uses_shared_allocation']=False;f=Path(tmp)/'wrong.json';f.write_text(json.dumps(d))
   with self.assertRaisesRegex(ValueError,'controller/replay'):validate(SHARED_FREE_CONTROLLER_SHA,ref(f))
if __name__=='__main__':unittest.main()
