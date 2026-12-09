"""Hash-bound simulation world ABI. No ROS or device I/O."""
import ctypes as C
import hashlib
from pathlib import Path


class World:
    def __init__(self, binary, digest, model, origins, start_ns=0, gap=0., phase=0., *, passive_substeps=None):
        assert hashlib.sha256(Path(binary).read_bytes()).hexdigest() == digest
        self.lib = lib = C.CDLL(str(binary))
        lib.shared_world_error.restype = C.c_char_p
        lib.shared_world_create.argtypes = [C.c_char_p, C.POINTER(C.c_double), C.c_uint64, C.c_double, C.c_double]
        lib.shared_world_create.restype = C.c_void_p
        lib.shared_world_receive.argtypes = [C.c_void_p, C.c_uint32, C.POINTER(C.c_uint8), C.c_uint64]
        lib.shared_world_advance.argtypes = [C.c_void_p, C.c_uint64]
        lib.shared_world_pop.argtypes = [C.c_void_p, C.POINTER(C.c_uint32), C.POINTER(C.c_uint8)]
        lib.shared_world_state.argtypes = [C.c_void_p, C.c_int, C.POINTER(C.c_double), C.POINTER(C.c_uint64)]
        lib.shared_world_destroy.argtypes = [C.c_void_p]
        lib.shared_world_destroy.restype = None
        self.passive_substeps = passive_substeps
        arguments = (str(model).encode(), (C.c_double*3)(*origins), start_ns, gap, phase)
        if passive_substeps is None:
            self.pointer = lib.shared_world_create(*arguments)
        else:
            if type(passive_substeps) is not int or passive_substeps not in (1, 2, 4):
                raise ValueError('Explicit passive refinement must be 1, 2 or 4')
            lib.shared_world_create_passive.argtypes = lib.shared_world_create.argtypes + [C.c_int]
            lib.shared_world_create_passive.restype = C.c_void_p
            lib.shared_world_coupling_stats.argtypes = [C.c_void_p, C.POINTER(C.c_double)]
            self.pointer = lib.shared_world_create_passive(*arguments, passive_substeps)
        if not self.pointer:
            raise RuntimeError(lib.shared_world_error().decode())
        self.data = (C.c_uint8*8)()
        self.identity = C.c_uint32()
        self.values = (C.c_double*22)()
        self.flags = (C.c_uint64*3)()

    def check(self, code):
        if code < 0:
            raise RuntimeError(self.lib.shared_world_error().decode())
        return code

    def receive(self, identity, data, at_ns):
        assert len(data) == 8
        self.check(self.lib.shared_world_receive(self.pointer, identity, (C.c_uint8*8)(*data), at_ns))

    def advance(self, now_ns):
        self.check(self.lib.shared_world_advance(self.pointer, now_ns))

    def replies(self):
        while self.check(self.lib.shared_world_pop(self.pointer, C.byref(self.identity), self.data)):
            yield self.identity.value, list(self.data)

    def state(self, axis):
        self.check(self.lib.shared_world_state(self.pointer, axis, self.values, self.flags))
        return list(self.values), list(self.flags)

    def close(self):
        if self.pointer:
            self.lib.shared_world_destroy(self.pointer)
            self.pointer = None

    def coupling_stats(self):
        if self.passive_substeps is None:
            raise ValueError('Statistics require the explicit passive world')
        values = (C.c_double*6)()
        self.check(self.lib.shared_world_coupling_stats(self.pointer, values))
        return dict(zip(('substeps', 'max_force_residual', 'max_work_residual',
                         'dissipated', 'accepted_steps', 'max_depth'), values))

    def peaks(self):
        """32 kHz grid peaks; active travel means C remains enabled."""
        self.lib.shared_world_peaks.argtypes = [C.c_void_p, C.POINTER(C.c_double)]
        values = (C.c_double*12)()
        self.check(self.lib.shared_world_peaks(self.pointer, values))
        return {axis + 1: dict(zip(('travel', 'speed', 'torque', 'C_enabled_travel'),
                                  values[axis * 4:axis * 4 + 4])) for axis in range(3)}
