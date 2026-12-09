import copy
import unittest

from virtual_heartbeat_binding import check, FORBIDDEN


class VirtualHeartbeatBindingTests(unittest.TestCase):
    def setUp(self):
        self.graph = dict(hardware_admission=False, commands=[dict(name=role)
            for role in ('broker', 'world', 'A', 'B', 'C', 'controller', 'legacy')])
        self.env = dict(ROS_DOMAIN_ID='209', ROS_LOCALHOST_ONLY='1')
        self.params = dict(backend='virtual', port='', private_fixed_c_endpoint=True)

    def test_default_reliable_dds_is_selected(self):
        self.assertEqual(check(self.graph, self.env, self.params)['effective_environments_checked'], 7)

    def test_every_serial_override_rejected_in_base_and_child_environment(self):
        for key in FORBIDDEN:
            for value in ('', 'dm-private-datagram897-v1'):
                with self.assertRaises(ValueError):
                    check(self.graph, dict(self.env, **{key: value}), self.params)
                for index in range(7):
                    graph = copy.deepcopy(self.graph)
                    graph['commands'][index]['environment_overrides'] = {key: value}
                    with self.assertRaises(ValueError):
                        check(graph, self.env, self.params)

    def test_environment_override_cannot_escape_isolation(self):
        for override in ({'ROS_DOMAIN_ID': '0'}, {'ROS_LOCALHOST_ONLY': '0'}):
            graph = copy.deepcopy(self.graph)
            graph['commands'][0]['environment_overrides'] = override
            with self.assertRaises(ValueError):
                check(graph, self.env, self.params)

    def test_serial_port_or_physical_endpoint_rejected(self):
        for override in ({'backend': 'serial'}, {'port': '/dev/ttyACM0'},
                         {'physical_fixed_c_endpoint': True}, {'private_fixed_c_endpoint': False}):
            with self.assertRaises(ValueError):
                check(self.graph, self.env, dict(self.params, **override))

    def test_incomplete_or_duplicate_process_group_rejected(self):
        for roles in (self.graph['commands'][:-1], self.graph['commands'][:-1] + [dict(name='broker')]):
            with self.assertRaises(ValueError):
                check(dict(self.graph, commands=roles), self.env, self.params)


if __name__ == '__main__':
    unittest.main()
