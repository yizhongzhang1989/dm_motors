import copy
import unittest
from types import SimpleNamespace
from startup_register_chronology import join_read, publisher_identity, capture_read_completion


def fixture():
    metadata=dict(length=8,channel=0,fd=False,brs=False,extended=False,rtr=False,error=False)
    tx=dict(kind='TX',stage='candidate',id=2047,data='0100335000000000',ns=150,at=180,**metadata)
    rx=dict(kind='RX',stage='candidate',id=0,data='010033500000c03f',ns=190,at=200,**metadata)
    frame=dict(can_id=2047,data=list(bytes.fromhex(tx['data'])),received_steady=150,**metadata)
    c=dict(stage='candidate',at=170,message=dict(epoch=12,token='a',client_name='/motor_1/motor_controller',origin=0,priority=0,active=False,dispatch_id=40,request_sequence=30,submitted_steady=110,selected_steady=120,expires_steady=1000,send_started_steady=130,send_completed_steady=160,frame=frame))
    args=dict(stage='candidate',axis=1,rid=80,epoch=12,token='a',client_name='/motor_1/motor_controller',matched_ns=100,now_ns=300)
    return [tx,rx],[c],args


class StartupReadChronology(unittest.TestCase):
    def test_normal(self):
        raw,c,args=fixture();v=join_read(raw,c,**args)
        self.assertEqual(v['raw'],0x3fc00000);self.assertFalse(v['reply_during_send'])

    def test_reply_during_send_and_reordered_observer_delivery(self):
        raw,c,args=fixture();raw[1].update(ns=140,at=145)
        self.assertTrue(join_read(raw,c,**args)['reply_during_send'])

    def test_missing_and_duplicate_evidence(self):
        for component in ('TX','RX','completion'):
            for operation in ('missing','duplicate'):
                with self.subTest(component=component,operation=operation):
                    raw,c,args=fixture();target=c if component=='completion' else raw
                    index=0 if component in ('TX','completion') else 1
                    if operation=='missing':target.pop(index)
                    else:target.append(copy.deepcopy(target[index]))
                    with self.assertRaises(ValueError):join_read(raw,c,**args)

    def test_identity_and_clock_rejections(self):
        changes=[('epoch',13),('token','b'),('client_name','/motor_2/motor_controller'),
                 ('origin',1),('active',True),('priority',4),('dispatch_id',0),
                 ('request_sequence',0),('submitted_steady',99),('submitted_steady',121),
                 ('selected_steady',131),('send_started_steady',151),
                 ('send_completed_steady',149),('send_completed_steady',180),
                 ('expires_steady',120),('submitted_steady',110.0)]
        for key,value in changes:
            with self.subTest(key=key,value=value):
                raw,c,args=fixture();c[0]['message'][key]=value
                with self.assertRaises(ValueError):join_read(raw,c,**args)
        for where,key,value in [('RX','ns',129),('RX','ns',301),('RX','ns',99),
                                ('RX','at',189),('TX','at',149),('TX','at',301),
                                ('completion','at',301),('completion','stage','previous')]:
            with self.subTest(where=where,key=key,value=value):
                raw,c,args=fixture();target=c[0] if where=='completion' else raw[0 if where=='TX' else 1]
                target[key]=value
                with self.assertRaises(ValueError):join_read(raw,c,**args)

    def test_wrong_frame_and_metadata(self):
        for key,value in [('can_id',2),('data',[2,0,51,80,0,0,0,0]),
                          ('received_steady',151),('length',7),('channel',1),('fd',True)]:
            with self.subTest(key=key):
                raw,c,args=fixture();c[0]['message']['frame'][key]=value
                with self.assertRaises(ValueError):join_read(raw,c,**args)
        raw,c,args=fixture();raw[1]['length']=7
        with self.assertRaises(ValueError):join_read(raw,c,**args)

    def test_dispatch_or_sequence_reuse_even_with_other_frame(self):
        for key in ('dispatch_id','request_sequence'):
            with self.subTest(key=key):
                raw,c,args=fixture();other=copy.deepcopy(c[0]);other['message']['frame']['data'][3]=7
                other['message']['dispatch_id']+=1;other['message']['request_sequence']+=1
                other['message'][key]=c[0]['message'][key];c.append(other)
                with self.assertRaises(ValueError):join_read(raw,c,**args)

    def test_scope_and_capture(self):
        raw,c,args=fixture();self.assertTrue(capture_read_completion(c[0]['message']))
        c[0]['message']['frame']['data'][3]=81
        self.assertFalse(capture_read_completion(c[0]['message']))
        args['rid']=81
        with self.assertRaises(ValueError):join_read(raw,c,**args)

    def test_graph_discovery_and_publisher_identity(self):
        subs=[SimpleNamespace(topic_name=t) for t in ('/can/main/status','/can/main/tx_completed')]
        good=lambda suffix:SimpleNamespace(node_name='can_bus',node_namespace='/can/main',endpoint_gid=bytes([1]*12+[0,0,0,suffix]))
        info={subs[0].topic_name:[good(1)],subs[1].topic_name:[good(2)]}
        node=SimpleNamespace(get_publishers_info_by_topic=lambda topic:info[topic])
        self.assertEqual(len(publisher_identity(node,subs)),2)
        for variant in ([],[good(2),good(3)],
                        [SimpleNamespace(node_name='',node_namespace='',endpoint_gid=bytes(16))],
                        [SimpleNamespace(node_name='wrong',node_namespace='/can/main',endpoint_gid=bytes([1]*16))],
                        [SimpleNamespace(node_name='can_bus',node_namespace='/can/main',endpoint_gid=bytes([2]*16))]):
            with self.subTest(variant=variant):
                info[subs[1].topic_name]=variant
                self.assertIsNone(publisher_identity(node,subs))


if __name__=='__main__':unittest.main()
