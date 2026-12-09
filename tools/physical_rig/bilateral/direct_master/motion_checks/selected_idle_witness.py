import math
LEGACY_SOURCE = "bilateral_b38c17e24969a0fc"
INPUT_IDS = ('disturbance_id', 'angle_offset_id')
INPUT_FLAGS = ('disturbance_active', 'angle_offset_active', 'angle_offset_ramping')
INPUT_ZERO = ('disturbance_remaining', 'disturbance_torque', 'disturbance_torque_a',
    'disturbance_torque_b', 'angle_offset_applied', 'angle_offset_remaining')
LEGACY_FIELDS = ('phase', 'stop_confirmed', 'controller_source', 'command_count',
    'angle_offset_target') + INPUT_IDS + INPUT_FLAGS + INPUT_ZERO

def finite(value):
    return type(value) in (float, int) and math.isfinite(value)

def idle_witness(row, expected_source=LEGACY_SOURCE):
    """One immutable IDLE identity. stop_confirmed is only a before/after gate."""
    if row['phase'] != 0 or row['controller_source'] != expected_source:
        raise ValueError('Original b38 must remain IDLE with its exact source')
    keys = ('command_count',) + INPUT_IDS
    if any(type(row[k]) is not int or not 0 <= row[k] <= (1 << 64)-1 for k in keys) or \
            any(row[k] is not False for k in INPUT_FLAGS) or \
            any(not finite(row[k]) or row[k] != 0 for k in INPUT_ZERO) or \
            not finite(row['angle_offset_target']):
        raise ValueError('Original b38 output/input witness changed or is active')
    return {k: row[k] for k in ('controller_source', 'angle_offset_target') + keys}
