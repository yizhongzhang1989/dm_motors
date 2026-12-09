"""Saved-schema normalization checks; no new measurements or hardware I/O."""
import copy
import os
from pathlib import Path
import tempfile
import unittest

from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import read
from complete_unloaded_binding import normalize_active,normalize_passive,current_inputs
from bind_unloaded_passive import specification

ROOT=Path(os.environ['UNLOADED_LIFECYCLE_TEST_ROOT'])
WORK=ROOT.parent


def fixture(root,role):
    old=WORK/'session1587-physical-task001'
    core=reference(WORK/'session1587ab-candidate-binding001/COMPLETED.json')
    p=put(root/'SCHEMA-PROFILE.json',dict(plan=read(core)['C_plan'],role=role,software_fixture=True))
    result=reference(old/'entry-reference002/RESULT.json')
    entry=put(root/'SCHEMA-ENTRY.json',dict(runtime_profile=p,current_binding=core,result=result,software_fixture=True))
    pins=reference(old/'supervisor/PHYSICAL-PINS.json')
    for name in('IDLE-RESULT003.json','LAUNCH-SNAPSHOT.json','ACTUAL-PROCESSES.json','ACTUAL-GRAPH.json','controller003.yaml'):
        (root/name).write_bytes((old/name).read_bytes())
    validation=read(reference(old/'PIN-VALIDATION001.json'));validation['pins']=pins
    put(root/'PIN-VALIDATION001.json',validation)
    c=put(root/'TASK-CONFIG.json',dict(role=role,runtime_profile=p,current_binding=core,entry_reference=entry,
        task_directory=str(root),output_directory=read(reference(old/'IDLE-RESULT003.json'))['output'],
        launch_pins=pins,owner_bundle=reference(ROOT/'task-owner-source005/BUILD.json'),hardware_admission=False))
    return c


class ObservationTests(unittest.TestCase):
    def test_active_saved_records_normalize_exactly(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);task=fixture(root,'active');normalized=normalize_active(task)
            receipt=read(normalized['deployment_receipt']);old=read(reference(WORK/'session1587-physical-task001/NORMALIZED-DEPLOYMENT-RECEIPT.json'))
            for key in('core_processes','epoch','recovery_binding','actual_deployment','independent_raw_audit','actual_broker_readback','current_reference'):
                self.assertEqual(receipt[key],old[key])
            self.assertEqual(read(normalized['broker_parameters']),read(old['broker_parameter_snapshot']))
            self.assertEqual(normalized['native_entry'],read(old['current_reference'])['summary']['native_entry'])

    def test_passive_origins_keep_actual_state_and_output81_provenance(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);task=fixture(root,'passive');normalized=normalize_passive(task)
            snapshot=read(normalized['snapshot_ref'])
            self.assertNotIn('feedback',snapshot)
            for axis,position in normalized['origin_positions'].items():
                self.assertEqual(position,snapshot['states'][axis]['position'])
            original=read(read(read(task)['entry_reference'])['result'])
            self.assertEqual(normalized['native_entry'],original['summary']['native_entry'])
            self.assertEqual(snapshot['source'],original['after'])

    def test_different_source_plan_rejected_before_outputs(self):
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);task=fixture(root,'active');c=read(task)
            p=read(c['runtime_profile']);p['plan']=reference(ROOT/'software-fixture-baseline003/profile/C-plan.csv')
            c['runtime_profile']=put(root/'WRONG-PROFILE.json',p)
            entry=read(c['entry_reference']);entry['runtime_profile']=c['runtime_profile']
            c['entry_reference']=put(root/'WRONG-ENTRY.json',entry)
            with self.assertRaisesRegex(ValueError,'Core source plan differs'):
                current_inputs(put(root/'WRONG-TASK.json',c))
            self.assertFalse((root/'NORMALIZED-DEPLOYMENT-RECEIPT.json').exists())

    def test_passive_specification_accepts_explicit_state_origins(self):
        old=ROOT/'software-fixture-passive005'
        config=read(reference(old/'TASK-SPEC.json'))
        old_snapshot=dict(states={a:dict(v,position=config['origins'][a])for a,v in config['identities'].items()},
            bus=dict(epoch=config['bus_identity']['epoch'],observer_dropped=config['bus_identity']['observer_dropped'],
                client_names=[v['name']for v in config['bus_identity']['clients']],
                client_tokens=[v['token']for v in config['bus_identity']['clients']]),
            controllers=dict(legacy=config['legacy_witness']))
        with tempfile.TemporaryDirectory()as d:
            root=Path(d);snapshot=copy.deepcopy(old_snapshot);snapshot.pop('feedback',None)
            snapshot_ref=put(root/'STATE-ORIGINS.json',snapshot)
            origins={a:s['position']for a,s in snapshot['states'].items()}
            ref=specification(task=root,runtime=ROOT/'runtime/passive',profile_ref=config['runtime_profile'],
                template=reference(old/'TASK-SPEC.json'),snapshot_ref=snapshot_ref,
                source_environment=config['source_environment'],native_entry=config['native_entry'],
                output=root/'capture',session='software_explicit_state_origins',origin_positions=origins)
            self.assertEqual(read(ref)['origins'],origins)


if __name__=='__main__':unittest.main()
