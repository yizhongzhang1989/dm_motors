"""Validate read-back broker settings before any endpoint can be armed."""

PARAMETERS = (
    'backend', 'port', 'private_fixed_c_endpoint', 'physical_fixed_c_endpoint',
    'fixed_c_endpoint_plan_sha256', 'supervision_timeout_ms',
    'supervision_duration_ms',
)


def check(actual, plan_sha256, *, backend, port):
    if (type(plan_sha256) is not str or len(plan_sha256) != 64
            or any(c not in '0123456789abcdef' for c in plan_sha256)):
        raise ValueError('Exact input SHA256 required')
    if backend not in ('virtual', 'serial') or type(port) is not str:
        raise ValueError('Explicit broker backend and port required')
    if (backend == 'virtual') != (port == ''):
        raise ValueError('Broker port does not match its execution scope')
    expected = dict(
        backend=backend, port=port,
        private_fixed_c_endpoint=backend == 'virtual',
        physical_fixed_c_endpoint=backend == 'serial',
        fixed_c_endpoint_plan_sha256=plan_sha256,
        supervision_timeout_ms=20, supervision_duration_ms=40000,
    )
    if type(actual) is not dict or set(actual) != set(PARAMETERS):
        raise ValueError('Complete broker parameter read-back required')
    different = [key for key, value in expected.items()
                 if type(actual[key]) is not type(value) or actual[key] != value]
    if different:
        raise ValueError('Broker/input binding differs: ' + ', '.join(different))
    return dict(consistent=True, plan_sha256=plan_sha256,
                backend=backend, hardware_admission=False)
