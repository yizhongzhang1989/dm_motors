"""Validate the selected virtual graph's effective heartbeat configuration.

Pure configuration checks; no subprocess, ROS initialization or device access.
The current broker supports default reliable DDS on the virtual backend. Its
private datagram and alternate QoS modes require an isolated serial backend.
"""
FORBIDDEN = ('DM_PHYSICAL_HEARTBEAT_DATAGRAM', 'DM_PRIVATE_HEARTBEAT_DATAGRAM',
             'DM_PRIVATE_HEARTBEAT_QOS')


def check(graph, environment, broker_parameters):
    if (graph.get('hardware_admission') is not False
            or broker_parameters.get('backend') != 'virtual'
            or broker_parameters.get('port') != ''
            or broker_parameters.get('private_fixed_c_endpoint') is not True
            or broker_parameters.get('physical_fixed_c_endpoint', False)):
        raise ValueError('Explicit virtual endpoint with an empty port required')
    roles = [item['name'] for item in graph['commands']]
    if len(roles) != 7 or set(roles) != {'broker', 'world', 'A', 'B', 'C', 'controller', 'legacy'}:
        raise ValueError('Exactly the declared isolated process group required')
    for item in graph['commands']:
        effective = dict(environment, **item.get('environment_overrides', {}))
        if effective.get('ROS_DOMAIN_ID') != '209' or effective.get('ROS_LOCALHOST_ONLY') != '1':
            raise ValueError('Virtual graph must remain in local domain209')
        if any(key in effective for key in FORBIDDEN):
            raise ValueError('Virtual graph requires default DDS heartbeat without serial overrides')
    return dict(passed=True, backend='virtual', heartbeat='default reliable DDS',
                effective_environments_checked=len(roles), hardware_admission=False)
