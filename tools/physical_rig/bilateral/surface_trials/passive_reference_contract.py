"""C-only reference firewall and finite passive-A observation windows.

No I/O or hardware admission. Instantiate separately in parent and monitor.
The caller must ALSO retain the signed C source proof, complete native-effort
guards, broker identity/watchdogs, independent STOP and raw/typed OffProof.
An observation or a requested STOP never establishes physical disabled state.
"""
import math
import struct

BIN = 25 / 65535
FD = bytes.fromhex('fffffffffffffffd')
FC = bytes.fromhex('fffffffffffffffc')
ZERO = bytes.fromhex('7fff7ff0000007ff')
WINDOWS = ((0., 2.), (4.5, 6.5), (11., 13.), (23., 25.))


def require(value, message):
    if not value:
        raise ValueError(message)


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class PassiveReferenceContract:
    def __init__(self, origins, c_source, observation_source, stop_sources,
                 epoch, c_position_codes, started):
        require(set(origins) == {1, 2, 3} and all(finite(v) for v in origins.values()),
                'Three finite absolute origins required')
        require(type(epoch) is int and epoch > 0 and finite(started), 'Clock/epoch required')
        names = [c_source, observation_source, *stop_sources]
        require(len(stop_sources) == 2 and len(set(names)) == 4
                and all(isinstance(s, str) and 0 < len(s) <= 128 for s in names),
                'Distinct C, observation and independent stop identities required')
        require(len(c_position_codes) == 2 and all(type(v) is int for v in c_position_codes)
                and 0 <= c_position_codes[0] <= c_position_codes[1] <= 65535,
                'Finite C wire position envelope required')
        self.origins = dict(origins)
        self.c_source, self.observation_source = c_source, observation_source
        self.stop_sources, self.epoch = tuple(stop_sources), epoch
        self.c_position_codes = tuple(c_position_codes)
        self.started = started
        self.armed = self.enabled = self.go = self.final_fence = self.abort_fence = None
        self.first_fc = self.first_zero = self.first_c_fd = None
        self.latest_state = {}
        self.windows = []
        self.operations = []
        self.startup_queries_discarded = []

    def permit_operation(self, role, axis, kind, operation, source, now):
        """Check BEFORE publishing, with a second check on observed traffic."""
        require(finite(now) and now >= self.started and role in ('parent', 'monitor'),
                'Unknown role or operation clock')
        require(axis in (1, 2, 3), 'Unknown axis')
        if kind == 2 and operation == 2 and source in self.stop_sources:
            require(self.abort_fence is not None or self.final_fence is not None,
                    'Supervisor DISABLE requires an explicit final/abort fence')
            require(source == self.stop_sources[0 if role == 'parent' else 1],
                    'Wrong independent STOP identity')
            return
        require(role == 'parent', 'Monitor may only DISABLE')
        if kind == 12:
            require(axis == 1 and operation == 1 and source == self.observation_source,
                    'Only declared passive-A read sessions may be armed')
            return
        require(axis == 3 and source == self.c_source and kind == 2,
                'A/B actuation or foreign C source forbidden')
        require(operation in (1, 2, 10), 'Only C ENABLE, source NEUTRAL and DISABLE permitted')
        if operation == 1:
            require(self.enabled is not None and self.go is None and self.first_c_fd is None
                    and 0 <= now-self.enabled <= .05, 'C ENABLE outside its finite fence')
        elif operation == 10:
            require(self.go is not None and self.go+26 <= now <= self.go+26.004,
                    'C normal NEUTRAL outside actual endpoint')
        else:
            require(self.go is not None and self.first_zero is not None
                    and self.first_zero+.1 <= now <= self.go+26.190,
                    'C DISABLE lacks actual100ms neutral or is late')

    def arm(self, now):
        require(self.armed is None and finite(now) and now >= self.started,
                'Repeated/nonfinite passive reference ARM')
        self.armed = now

    def enable_fence(self, now):
        require(self.enabled is None and finite(now) and now >= self.started,
                'Repeated/nonfinite C enable fence')
        require(set(self.latest_state) == {1, 2, 3}, 'Missing disabled entry states')
        for row, observed in self.latest_state.values():
            require(now-observed < .020 and row['phase'] == row['status'] == 0,
                    'C enable requires fresh disabled ABC entry')
        require(self.armed is not None and self.windows and self.windows[0]['reply'] is not None
                and self.windows[0]['last'] is not None
                and 0 <= now-self.windows[0]['last']['rx_steady']*1e-9 < .020,
                'C enable requires the initial passive-A observation')
        self.enabled = now

    def start(self, actual_go):
        require(self.enabled is not None and self.first_fc is not None and self.go is None
                and finite(actual_go) and self.first_fc <= actual_go <= self.enabled+.05,
                'GO requires actual C enable and finite startup')
        self.go = actual_go

    def abort(self, now):
        require(finite(now) and now >= self.started, 'Invalid abort time')
        if self.abort_fence is None:
            self.abort_fence = now

    def final_stop(self, now):
        require(self.first_c_fd is not None and finite(now) and now >= self.first_c_fd,
                'Final ABC STOP before actual normal C FD')
        if self.final_fence is None:
            self.final_fence = now

    def state(self, axis, row, now):
        require(axis in (1, 2, 3) and row['motor_id'] == axis
                and finite(now) and now >= self.started, 'Invalid state identity/clock')
        require(row['mode'] == 1 and row['ready'] and row['absolute_position_valid']
                and not any(row[k] for k in ('host_fault', 'device_fault', 'control_owner', 'task_active')),
                'Passive reference identity/fault/task changed')
        if (self.armed is None and finite(row['feedback_receive_time']) and
                row['feedback_receive_time'] < now-.020 and row['phase']==row['status']==0
                and not row['target_active'] and not row['active_source']):
            return  # Queued inactive startup data cannot qualify C_ENABLE.
        require(finite(row['feedback_receive_time']) and 0 <= now-row['feedback_receive_time'] < .020,
                'State native feedback20ms stale')
        require(all(finite(row[k]) for k in ('position', 'velocity', 'torque')),
                'Nonfinite physical state')
        require(abs(row['velocity']) <= .5 and abs(row['torque']) <= .8,
                'Speed or reported torque boundary')
        travel = 2*BIN if axis == 2 else .2
        require(abs(row['position']-self.origins[axis]) <= travel+1e-12,
                'Passive reference travel boundary')
        if axis in (1, 2):
            require(row['phase'] == row['status'] == 0 and not row['target_active']
                    and not row['active_source'] and not row['output_inhibited'],
                    'A/B must remain electrically disabled throughout reference')
        else:
            require(row['active_source'] in ('', self.c_source), 'Foreign C owner')
            require(self.enabled is not None or row['phase'] == row['status'] == 0,
                    'C active before explicit enable fence')
        self.latest_state[axis] = (dict(row), now)

    def target(self, axis, row, now):
        require(axis == 3 and row['client_id'] == self.c_source,
                'Any A/B target is forbidden in a passive reference')
        require(finite(now) and now >= self.started, 'Invalid target clock')
        # Full sequence, source clock, codec and signed guard checks belong to
        # the separately retained C source proof; this firewall cannot replace it.

    def wire(self, frame, now):
        require(frame['length'] == 8 and not any(frame[k] for k in ('fd', 'error', 'extended', 'rtr')),
                'Invalid raw frame type')
        stamp = frame['received_steady']*1e-9
        a = frame['can_id'];data = bytes(frame['data'])
        readonly = (a==2047 and len(data)==8 and data[0] in (1,2,3) and data[1]==0
                    and (data[2]==0x33 and data[4:]==bytes(4) or data[2:]==bytes([0xcc,0,0,0,0,0])))
        if self.armed is None and readonly and finite(now) and stamp<now-.020:
            self.startup_queries_discarded.append(dict(stamp=stamp,observed=now,data_hex=data.hex()))
            return  # Queued readonly startup traffic never establishes live guard/ARM evidence.
        require(finite(now) and 0 <= now-stamp < .020, 'Raw TX20ms stale/future')
        if a in (1, 2):
            require(data == FD, 'A/B native command or ENABLE forbidden')
            return
        if a == 2047:
            require(data[0] in (1, 2, 3) and data[1] == 0
                    and (data[2] == 0x33 and data[4:] == bytes(4)
                         or data[2:] == bytes([0xcc, 0, 0, 0, 0, 0])),
                    'Only readonly register/feedback queries permitted')
            return
        require(a == 3, 'Unbound CAN destination')
        if data == FC:
            require(self.enabled is not None and self.first_fc is None
                    and self.enabled <= stamp <= self.enabled+.05
                    and self.first_c_fd is None, 'Unexpected/repeated C ENABLE frame')
            self.first_fc = stamp
        elif data == FD:
            if self.abort_fence is None:
                require(self.go is not None and self.first_zero is not None
                        and self.first_zero+.1 <= stamp <= self.go+26.190,
                        'Normal C FD requires actual neutral100ms within190ms')
            if self.first_c_fd is None:self.first_c_fd = stamp
        else:
            require(self.enabled is not None and self.first_c_fd is None,
                    'C native output before ENABLE fence or after FD')
            if data == ZERO:
                if self.go is not None and stamp >= self.go+26 and self.first_zero is None:
                    require(stamp <= self.go+26.004, 'Actual C zero later than4ms')
                    self.first_zero = stamp
                return
            require(self.first_zero is None, 'C nonzero output returned after withdrawal')
            p=int.from_bytes(data[:2],'big');v=(data[2]<<4)|(data[3]>>4)
            kp=((data[3]&15)<<8)|data[4];kd=(data[5]<<4)|(data[6]>>4)
            ff=((data[6]&15)<<8)|data[7]
            require(self.c_position_codes[0] <= p <= self.c_position_codes[1]
                    and (v,kp,kd,ff) == (2047,82,1638,2047), 'C wire loading gains/envelope changed')

    def request_window(self, row, now):
        require(self.armed is not None and len(self.windows) < len(WINDOWS), 'No undeclared read session')
        index=len(self.windows);start,end=WINDOWS[index]
        require(index == 0 or self.go is not None, 'Later read windows require actual GO')
        anchor=self.armed if index==0 else self.go
        require(anchor+start <= now <= anchor+start+(.05 if index==0 else .020), 'Read session outside declared start')
        require(row['client_id']==self.observation_source and row['kind']==12
                and row['operation']==1 and row['duration']==end-start and row['valid_for']==.05
                and row['addresses']==[81] and not row['raw_values'] and not row['write']
                and not row['token'] and not row['owner'] and row['mode']==0
                and not row['data'] and row['value']==0 and row['task_id']==0 and row['operation_id']==0,
                'Passive-A observation is not an exact readonly request')
        require(type(row['request_id']) is int and row['request_id']>0
                and all(w['request_id']!=row['request_id'] for w in self.windows), 'Repeated observation request')
        if self.windows:require(now>self.windows[-1]['requested']+2.1, 'Overlapping/nonexpired observation renewal')
        self.windows.append(dict(index=index,request_id=row['request_id'],requested=now,duration=end-start,
                                 reply=None,epoch=None,last=None,samples=0,first=None))

    def window_reply(self, row, now):
        matches=[w for w in self.windows if w['request_id']==row['request_id']]
        require(len(matches)==1 and row['client_id']==self.observation_source and row['kind']==12,
                'Observation reply has no matching request')
        w=matches[0]
        require(w['reply'] is None and row['success'] and 0<=now-w['requested']<=.05,
                'Observation reply failed/replayed/late')
        w['reply']=now

    def observation(self, row, now):
        matches=[w for w in self.windows if w['requested']<=row['requested_steady']*1e-9
                 <=w['requested']+w['duration']+.05]
        require(len(matches)==1, 'Output81 outside a declared passive session')
        w=matches[0]
        require(row['valid'] and row['state']==1 and not row['session_locked']
                and not row['device_sample_time_known'] and row['motor_id']==1
                and row['source_id']==self.observation_source and row['task_id']==0
                and row['bus_epoch']==self.epoch and row['register_address']==81
                and row['sensor']=='output_encoder' and finite(row['output_position']),
                'Invalid passive-A output observation')
        stamps=[row[k] for k in ('requested_steady','tx_steady','rx_steady','completed_steady')]
        require(all(type(t)is int and t>0 for t in stamps) and stamps==sorted(stamps)
                and stamps[-1]-stamps[0]<20_000_000 and 0<=now-stamps[-1]*1e-9<.020,
                'Invalid/stale passive observation transaction')
        require(struct.unpack('<f',struct.pack('<I',row['raw_value']))[0]==row['output_position'],
                'Output81 value differs from raw register bits')
        if w['epoch'] is None:w['epoch']=row['observation_epoch']
        require(type(w['epoch'])is int and w['epoch']>0 and w['epoch']==row['observation_epoch'],
                'Passive observation lineage changed within session')
        if w['last'] is not None:
            require(row['completed_count']==w['last']['completed_count']+1
                    and 0<row['rx_steady']-w['last']['rx_steady']<20_000_000,
                    'Passive output count/gap changed')
        else:w['first']=dict(row)
        w['last']=dict(row);w['samples']+=1

    def tick(self, now):
        require(finite(now) and now>=self.started, 'Invalid supervisor clock')
        if self.enabled is not None and self.abort_fence is None:
            require(all(a in self.latest_state and 0<=now-self.latest_state[a][1]<.020 for a in (1,2,3)),
                    'ABC state coverage lost')
            require(now<=self.enabled+32., 'Finite reference ceiling exceeded')
        if self.go is not None and self.abort_fence is None:
            if now>self.go+26.004:require(self.first_zero is not None, 'Normal source withdrawal missing')
            if now>self.go+26.190:require(self.first_c_fd is not None, 'Normal C FD missing')
            for i,(start,end) in enumerate(WINDOWS):
                if now>self.go+start+.020:require(len(self.windows)>i, 'Declared observation window not requested')
            for w in self.windows:
                if now>w['requested']+.05:
                    require(w['reply'] is not None and w['first'] is not None, 'Read session lacks reply/first output')
                if w['requested']+.05<now<w['requested']+w['duration']:
                    require(w['last'] is not None and 0<=now-w['last']['rx_steady']*1e-9<.020,
                            'Declared passive observation window stale')
