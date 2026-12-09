"""Copy every field of the deployed MotorState without recursive ROS reflection.

Bind the exact schema once before subscriptions start. The result owns all nested
containers; no state, error, identity, timestamp or target fields are omitted.
This changes serialization work only, never a freshness or control predicate.
"""

_STATE_TYPES = {'header': 'std_msgs/Header', 'motor_id': 'uint8', 'master_id': 'uint16', 'phase': 'uint8', 'simulated': 'boolean', 'feedback_fresh': 'boolean', 'status': 'uint8', 'position': 'double', 'velocity': 'double', 'torque': 'double', 'mos_temperature': 'uint8', 'rotor_temperature': 'uint8', 'feedback_age': 'double', 'feedback_count': 'uint64', 'error': 'string', 'pmax': 'double', 'vmax': 'double', 'tmax': 'double', 'position_limit': 'double', 'velocity_limit': 'double', 'torque_limit': 'double', 'kp_limit': 'double', 'kd_limit': 'double', 'period_ms': 'double', 'max_period_ms': 'double', 'control_rate': 'double', 'actual_control_rate': 'double', 'control_cycle_count': 'uint64', 'deadline_misses': 'uint64', 'name': 'string', 'mode': 'uint8', 'ready': 'boolean', 'control_owner': 'string', 'active_source': 'string', 'lease_remaining': 'double', 'task_active': 'boolean', 'native_position': 'double', 'absolute_position': 'double', 'absolute_position_valid': 'boolean', 'position_wraps': 'int64', 'native_velocity': 'double', 'native_torque': 'double', 'direction': 'double', 'software_offset': 'double', 'position_min': 'double', 'position_max': 'double', 'feedback_receive_time': 'double', 'feedback_rate': 'double', 'rejected_commands': 'uint64', 'requested_target': 'dm_motor_interfaces/MotorTarget', 'active_target': 'dm_motor_interfaces/MotorTarget', 'period_p50_ms': 'double', 'period_p95_ms': 'double', 'period_p99_ms': 'double', 'fault_group': 'string', 'target_active': 'boolean', 'maintenance_available': 'boolean', 'activity_available': 'boolean', 'host_fault': 'boolean', 'output_inhibited': 'boolean', 'mos_temperature_stop': 'double', 'rotor_temperature_stop': 'double', 'device_fault': 'boolean', 'status_text': 'string', 'host_protection_enabled': 'boolean', 'accepted_target_sequence': 'uint64', 'applied_target_sequence': 'uint64', 'target_accept_latency_ms': 'double'}
_TARGET_TYPES = {'mode': 'uint8', 'position': 'double', 'velocity': 'double',
                 'kp': 'double', 'kd': 'double', 'torque': 'double',
                 'velocity_limit': 'double', 'current_ratio': 'double'}
_HEADER_TYPES = {'stamp': 'builtin_interfaces/Time', 'frame_id': 'string'}
_TIME_TYPES = {'sec': 'int32', 'nanosec': 'uint32'}


def make_motor_state_snapshot(message_type):
    """Return a full-value copier after checking all four generated ROS schemas."""
    prototype = message_type()
    target_type = type(prototype.active_target)
    header_type = type(prototype.header)
    time_type = type(prototype.header.stamp)
    for cls, expected in ((message_type, _STATE_TYPES), (target_type, _TARGET_TYPES),
                          (header_type, _HEADER_TYPES), (time_type, _TIME_TYPES)):
        if dict(cls.get_fields_and_field_types()) != expected:
            raise ValueError('MotorState snapshot schema changed: ' + cls.__name__)
    if type(prototype.requested_target) is not target_type:
        raise ValueError('Requested/active target types differ')
    fields = tuple(_STATE_TYPES)
    target_fields = tuple(_TARGET_TYPES)

    def snapshot(message):
        if type(message) is not message_type:
            raise TypeError('Expected the bound MotorState type')
        row = {key: getattr(message, key) for key in fields}
        header = message.header
        stamp = header.stamp
        row['header'] = {'stamp': {'sec': stamp.sec, 'nanosec': stamp.nanosec},
                         'frame_id': header.frame_id}
        row['requested_target'] = {key: getattr(message.requested_target, key)
                                   for key in target_fields}
        row['active_target'] = {key: getattr(message.active_target, key)
                                for key in target_fields}
        return row

    return snapshot
