"""Hash-bound, single-owner Python bridge to the finite C++ onset policy.

This module has no motor, ROS, enable, or STOP interface. The caller owns all
freshness, timing, physical guards, independent STOP and disabled-tail checks.
"""
import ctypes as C
from dataclasses import dataclass
import hashlib
from pathlib import Path
import threading


@dataclass(frozen=True)
class Target:
    phase: int
    torque_code: int
    damping_code: int
    reason: int
    velocity_code: int
    a_velocity_code: int
    a_damping_code: int
    a_torque_code: int

    def parameters(self, axis):
        """A FF goes through the selected residual adapter; C uses floor codec."""
        if axis == 1:
            v, d, t = self.a_velocity_code, self.a_damping_code, self.a_torque_code
            torque = -10. + t * 20. / 4095.
        elif axis == 3:
            v, d, t = self.velocity_code, self.damping_code, self.torque_code
            torque = -10. + (t + .5) * 20. / 4095.
        else:
            raise ValueError('Only A and C belong to this diagnostic')
        return dict(mode=1, position=0., velocity=-50. + (v + .5) * 100. / 4095.,
                    kp=0., kd=(d + .5) * 5. / 4095., torque=torque,
                    velocity_limit=0., current_ratio=0.)


class Policy:
    def __init__(self, binary, sha256, start, origin, direction, axis=3, sensor='compact'):
        path = Path(binary).resolve(strict=True)
        if hashlib.sha256(path.read_bytes()).hexdigest() != sha256:
            raise ValueError('Onset policy binary hash mismatch')
        if type(direction) is not int or direction not in (-1, 1):
            raise ValueError('Signed integer direction required')
        if type(axis) is not int or axis not in (1, 3):
            raise ValueError('A/C integer observation axis required')
        if sensor not in ('compact', 'output81_motion', 'output81_joint_motion') or (sensor != 'compact' and (axis != 1 or origin is not None)):
            raise ValueError('Output motion requires A, no rotor origin, and the explicit output81 sensor')
        self._axis = axis
        self._sensor = sensor
        self._lib = lib = C.CDLL(str(path))
        self._owner = threading.get_ident()
        self._closed = False
        self._failed = False
        lib.onset_abi_version.argtypes = []
        lib.onset_abi_version.restype = C.c_uint
        lib.onset_error.argtypes = []
        lib.onset_error.restype = C.c_char_p
        lib.onset_create.argtypes = [C.c_double, C.c_double, C.c_int]
        lib.onset_create.restype = C.c_void_p
        lib.onset_observe.argtypes = [C.c_void_p, C.c_double, C.c_uint64, C.c_double, C.c_double]
        lib.onset_observe.restype = C.c_int
        lib.onset_step.argtypes = [C.c_void_p, C.c_int, C.POINTER(C.c_int32), C.c_size_t]
        lib.onset_step.restype = C.c_int
        lib.onset_destroy.argtypes = [C.c_void_p]
        lib.onset_destroy.restype = None
        if lib.onset_abi_version() != 1:
            raise ValueError('Onset policy ABI version mismatch')
        if axis == 1:
            lib.onset_witness_abi_version.argtypes = []
            lib.onset_witness_abi_version.restype = C.c_uint
            if lib.onset_witness_abi_version() != 1:
                raise ValueError('Onset witness ABI version mismatch')
            lib.onset_create_for_axis.argtypes = [C.c_double, C.c_double, C.c_int, C.c_int]
            lib.onset_create_for_axis.restype = C.c_void_p
            lib.onset_brake_for_travel_reserve.argtypes = [C.c_void_p]
            lib.onset_brake_for_travel_reserve.restype = C.c_int
            if sensor in ('output81_motion', 'output81_joint_motion'):
                lib.onset_output_motion_abi_version.argtypes = []
                lib.onset_output_motion_abi_version.restype = C.c_uint
                if lib.onset_output_motion_abi_version() != 1:
                    raise ValueError('Output motion ABI version mismatch')
                lib.onset_create_output_motion.argtypes = [C.c_double, C.c_int]
                lib.onset_create_output_motion.restype = C.c_void_p
                lib.onset_observe_output.argtypes = [C.c_void_p, C.c_double, C.c_uint64, C.c_double]
                lib.onset_observe_output.restype = C.c_int
                if sensor == 'output81_joint_motion':
                    lib.onset_joint_motion_abi_version.argtypes = []
                    lib.onset_joint_motion_abi_version.restype = C.c_uint
                    if lib.onset_joint_motion_abi_version() != 1:
                        raise ValueError('Joint motion ABI version mismatch')
                    lib.onset_create_joint_motion.argtypes = [C.c_double, C.c_int]
                    lib.onset_create_joint_motion.restype = C.c_void_p
                    lib.onset_step_observed.argtypes = [C.c_void_p, C.c_int, C.c_double, C.POINTER(C.c_int32), C.c_size_t]
                    lib.onset_step_observed.restype = C.c_int
                    self._pointer = lib.onset_create_joint_motion(start, direction)
                else:
                    self._pointer = lib.onset_create_output_motion(start, direction)
            else:
                self._pointer = lib.onset_create_for_axis(start, origin, direction, axis)
        else:
            self._pointer = lib.onset_create(start, origin, direction)
        if not self._pointer:
            raise ValueError(lib.onset_error().decode())
        self._output = (C.c_int32 * 8)()

    def _check(self):
        if threading.get_ident() != self._owner:
            raise RuntimeError('Onset policy must have one thread owner')
        if self._closed or self._failed:
            raise RuntimeError('Closed or failed onset policy')

    def _result(self, result):
        if result:
            self._failed = True
            raise ValueError(self._lib.onset_error().decode())

    def observe(self, receive, sequence, position, velocity):
        self._check()
        if type(sequence) is not int or not 1 <= sequence <= 2**64 - 1:
            self._failed = True
            raise ValueError('Positive uint64 feedback sequence required')
        self._result(self._lib.onset_observe(self._pointer, receive, sequence, position, velocity))

    def at(self, tick, decision_time=None):
        self._check()
        if type(tick) is not int or not 0 <= tick <= 1792:
            self._failed = True
            raise ValueError('Finite integer source tick required')
        if self._sensor == 'output81_joint_motion':
            if decision_time is None:
                self._failed = True
                raise ValueError('Joint motion requires explicit decision time')
            self._result(self._lib.onset_step_observed(self._pointer, tick, decision_time, self._output, 8))
        else:
            if decision_time is not None:
                self._failed = True
                raise ValueError('Decision-time API belongs only to joint motion')
            self._result(self._lib.onset_step(self._pointer, tick, self._output, 8))
        return Target(*self._output)

    def observe_output(self, receive, sequence, position):
        self._check()
        if self._sensor not in ('output81_motion', 'output81_joint_motion') or type(sequence) is not int or not 1 <= sequence <= 2**64 - 1:
            self._failed = True
            raise ValueError('Selected output witness and positive uint64 sequence required')
        self._result(self._lib.onset_observe_output(self._pointer, receive, sequence, position))

    def brake_for_travel_reserve(self):
        self._check()
        if self._axis != 1:
            self._failed = True
            raise ValueError('Travel reserve requires opposed A observation')
        self._result(self._lib.onset_brake_for_travel_reserve(self._pointer))

    def close(self):
        if threading.get_ident() != self._owner:
            raise RuntimeError('Only owner can destroy onset policy')
        if not self._closed:
            self._lib.onset_destroy(self._pointer)
            self._closed = True

    def __enter__(self):
        self._check()
        return self

    def __exit__(self, *_):
        self.close()
