"""Independent read-only CAN readers for the AB recorder, with pinned binaries.

Each direction has a C++ DDS reader and a loss-detecting nonblocking pipe. The
recorder drains these before its typed ROS callbacks; it owns both children.
No motor publisher, register client or transport socket is created here.
"""
import hashlib
import importlib.util
from pathlib import Path
import time

ROOT = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact')
READER = Path('/home/robot/Documents/dm_motors/tools/physical_rig/bilateral/surface_trials/ab_recording_pipe.py')
READER_SHA = '502c0694c8ae9c2b30bcebdaaf5552dbb5d62257756b96910783b024cd7f9e97'
BINARIES = {
    'RX': (ROOT/'raw-observer-build/build/raw_rx_observer', '3c3426d420b13444de8c3b45556a1ac69d944d662a7c65240e0859bb5fc0572d'),
    'TX': (ROOT/'surface19-raw-tx-build/build/raw_tx_observer', 'dfd38f7a85d4bbb2ff25c12aa2431161eefc2c6cb4cb549162bd224fa6ff5ff3'),
}


class RecordingWire:
    def __init__(self, emit):
        if hashlib.sha256(READER.read_bytes()).hexdigest() != READER_SHA:
            raise ValueError('Pinned raw pipe reader changed')
        spec = importlib.util.spec_from_file_location('ab_recording_pipe', READER)
        reader = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(reader)
        self.emit = emit
        self.pipes = {}
        self.latest_source = {}
        self.max_lag = dict(RX=0., TX=0.)
        self.closure = None
        try:
            for kind, (binary, digest) in BINARIES.items():
                self.pipes[kind] = reader.RawRxPipe(str(binary), digest)
        except BaseException:
            self.close()
            raise

    def receive(self, kind, row, now):
        source = row['received_steady']*1e-9
        if source <= self.latest_source.get(kind, 0.) or source > now+.001:
            raise ValueError('Raw acquisition clock regressed or is in the future')
        self.latest_source[kind] = source
        self.max_lag[kind] = max(self.max_lag[kind], now-source)
        saved = dict(kind=kind, host_ns=round(now*1e9), **row)
        saved['data_hex'] = bytes(saved.pop('data')).hex()
        self.emit('wire', saved)

    def drain(self):
        for kind, pipe in self.pipes.items():
            pipe.drain(lambda row, now, k=kind: self.receive(k, row, now),
                       max_frames=96, budget=.0008)

    def ready(self, now):
        return len(self.pipes) == 2 and all(
            pipe.sequence and 0 <= now-self.latest_source.get(kind, 0.) < .020
            for kind, pipe in self.pipes.items())

    def close(self):
        if self.closure is not None:
            return self.closure
        rows = {}
        for kind, pipe in self.pipes.items():
            try:
                rows[kind] = pipe.close()
            except BaseException as error:
                rows[kind] = dict(error=repr(error), returncode=None)
        self.closure = dict(children=rows, max_delivery_lag_s=self.max_lag,
                            latest_source=self.latest_source,
                            reader=dict(path=str(READER), sha256=READER_SHA),
                            binaries={k:dict(path=str(p),sha256=h) for k,(p,h) in BINARIES.items()},
                            success=len(rows)==2 and all(v.get('returncode')==0 for v in rows.values()))
        return self.closure
