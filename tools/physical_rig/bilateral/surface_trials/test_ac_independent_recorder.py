import unittest
import ac_independent_recorder as r


class RecorderTests(unittest.TestCase):
    def test_controller_only_legacy(self):
        self.assertEqual(len(r.controller_bindings('/bilateral_control',r.LEGACY_SOURCE)),1)
        with self.assertRaises(ValueError):r.controller_bindings('/research',r.LEGACY_SOURCE)

    def test_both_target_sources_prove_own_delivery(self):
        a='identify_private_A_93';c='identify_private_C_93'
        proof=r.JointTargetReadiness(r.target_bindings(a,c))
        proof.observe(dict(axis=1,client_id=a,topic='/motor_1/target',sequence=1,host_time=1.))
        self.assertEqual([x['type']for x in proof.drain_ready()],['TARGETS_READY'])
        self.assertFalse(proof.drain_ready())
        proof.observe(dict(axis=3,client_id=c,topic='/motor_3/target',sequence=1,host_time=1.001))
        self.assertEqual([x['type']for x in proof.drain_ready()],['C_TARGETS_READY'])
        self.assertFalse(proof.quality())
        self.assertEqual(proof.snapshot(),[dict(source=a,axes=[1]),dict(source=c,axes=[3])])

    def test_foreign_source_B_and_wrong_topic_never_fill_gate(self):
        a='identify_private_A_93';c='identify_private_C_93'
        for axis,source,topic in [(1,c,'/motor_1/target'),(2,a,'/motor_2/target'),(1,a,'/motor_1/setpoint')]:
            with self.subTest(axis=axis,source=source,topic=topic):
                proof=r.JointTargetReadiness(r.target_bindings(a,c))
                proof.observe(dict(axis=axis,client_id=source,topic=topic,sequence=1,host_time=1.))
                self.assertFalse(proof.drain_ready());self.assertTrue(proof.quality())


if __name__=='__main__':unittest.main()
