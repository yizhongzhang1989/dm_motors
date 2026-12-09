"""A/C output81-only observations on the existing125Hz query schedule.

A retains ordinary source eligibility and30ms unheld targets; C retains the
short-source opt-in and50ms targets. A's optional alternating diagnostic is off.
No additional queries, changed force targets or relaxed freshness limits.
"""
POLICIES = {
    1: dict(registers=(81,), output_completed_stride=1, output_nominal_rate=125.,
            alternate_long_source=False,
            short_source=False, target_validity=.03),
    3: dict(registers=(81,), output_completed_stride=1, output_nominal_rate=125.,
            alternate_long_source=True,
            short_source=True, target_validity=.05),
}


def validate_binding(axis, parameters, target):
    """Use actual startup parameters and target envelope; never infer from source names."""
    expected = POLICIES[axis]
    short = parameters.get('allow_short_source_output_observation', False)
    if (type(short) is not bool or short != expected['short_source']
            or parameters['alternate_long_source_position_observation'] is not expected['alternate_long_source']
            or parameters['position_observation_sensor'] != 'output'
            or parameters['native_position_observation_rate'] != 125.
            or target['hold_until_lease_expiry'] is not False
            or target['valid_for'] != expected['target_validity']
            or target['target']['mode'] != 1):
        raise ValueError('Actual driver/source policy differs from the bound trial')
    return dict(expected)


def expected_completed_stride(axis):
    if type(axis) is not int or axis not in POLICIES:
        raise ValueError('Only the bound A/C source policies are defined')
    return POLICIES[axis]['output_completed_stride']


def consecutive_output(axis, previous, current):
    stride = expected_completed_stride(axis)
    keys = ('observation_id', 'completed_count', 'rx_steady')
    if any(type(row[k]) is not int or row[k] <= 0
           for row in (previous, current) for k in keys):
        return False
    return (current['observation_id'] > previous['observation_id']
            and current['completed_count'] == previous['completed_count'] + stride
            and current['rx_steady'] > previous['rx_steady'])
