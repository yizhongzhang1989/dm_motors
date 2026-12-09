"""Read actual active/passive captures after their independent raw audit.

No ROS or motor I/O. Both existing recorder formats feed the same numerical
evaluator. Capture hashes, native/typed lineage, independent register81 replies
and the complete current source profile are checked here as well.
"""
import bisect
import csv
import hashlib
import json
import math
from pathlib import Path
import struct
import numpy as np
import ac_raw_capture as ipc
import free_burden_start_reverse26 as profile
from unloaded_burden_evidence import command_effort_trace


def reference(path):
    p = Path(path)
    return dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def checked(ref):
    if reference(ref['path']) != ref:
        raise ValueError('Capture reference changed: '+ref['path'])
    return Path(ref['path'])


def read(ref):
    return json.loads(checked(ref).read_text())


def contains_ref(obj, ref):
    if isinstance(obj, dict):
        return obj == ref or any(contains_ref(v, ref) for v in obj.values())
    return isinstance(obj, list) and any(contains_ref(v, ref) for v in obj)


def records(ref):
    with checked(ref).open() as stream:
        return [json.loads(line) for line in stream]


def load_wire(spec, audit):
    result = []
    for item in spec:
        ref = item['file']
        if not contains_ref(audit, ref):
            raise ValueError('Wire not bound by the independent physical audit')
        if item['format'] == 'json':
            for row in records(ref):
                if row['length'] != 8 or any(row[k] for k in ('fd', 'error', 'extended', 'rtr')):
                    raise ValueError('Malformed actual CAN frame')
                result.append(dict(kind=row['kind'], id=row['can_id'],
                                   ns=row['received_steady'], data=row['data_hex']))
        elif item['format'] == 'ipc':
            data = checked(ref).read_bytes()
            if len(data) % ipc.RECORD_SIZE or item['direction'] not in ('RX', 'TX'):
                raise ValueError('Incomplete original IPC capture')
            for i in range(0, len(data), ipc.RECORD_SIZE):
                packet = data[i+ipc.OBSERVED.size:i+ipc.RECORD_SIZE]
                row = ipc.unpack(packet, i//ipc.RECORD_SIZE+1)
                if row['length'] != 8 or ipc.PACKET.unpack(packet)[5] != 0:
                    raise ValueError('Malformed original IPC frame')
                result.append(dict(kind=item['direction'], id=row['can_id'],
                                   ns=row['received_steady'], data=bytes(row['data']).hex()))
        else:
            raise ValueError('Unknown recorder wire format')
    return result


def decode_feedback(data):
    return (int.from_bytes(data[1:3], 'big')*25/65535-12.5,
            ((data[3]<<4)|(data[4]>>4))*100/4095-50,
            (((data[4]&15)<<8)|data[5])*20/4095-10)


def load_capture(spec):
    """Spec references actual audit, wire, source, recorder and restoration files.

    Missing/mutated raw evidence raises; valid historical input with another
    waveform is retained as ineligible, never relabelled as the current profile.
    The separate numerical pair/cohort evaluator still decides acceptance.
    """
    if spec['schema'] != 1 or spec['kind'] not in ('active', 'passive'):
        raise ValueError('Current active/passive capture descriptor required')
    audit = read(spec['physical_audit'])
    active = spec['kind'] == 'active'
    audit_ok = (audit.get('protocol_passed') is True and
                audit.get('original_execution_complete') is True and
                audit.get('normal_interval_qualified') is True) if active else (
                audit.get('normal_protocol_passed') is True and
                all(audit['roles'][r]['protocol_success'] is True for r in ('parent', 'monitor')))
    if not audit_ok:
        raise ValueError('Independent physical audit did not qualify the capture')
    source = read(spec['source_summary'])
    parent = read(spec['parent_result'])
    for key in ('source_summary', 'parent_result'):
        if not contains_ref(audit, spec[key]):
            raise ValueError('Capture file not bound by physical audit: '+key)
    restore = read(spec['restoration_binding'])
    restore_audit = read(restore['raw_audit'])
    restored = (restore.get('completed') is True and restore.get('no_enable_requested') is True
                and restore.get('motion_admitted') is False and restore_audit.get('passed') is True
                and restore_audit.get('all_ABC_actual_disabled') is True)
    go = source['started']
    if not math.isfinite(go) or source.get('success') is not True:
        raise ValueError('Actual successful source start required')
    wire = load_wire(spec['wire'], audit)
    tx, rx, feedback = {}, {}, {}
    for row in wire:
        if row['kind'] not in ('TX', 'RX'):
            raise ValueError('Invalid wire direction')
        data = bytes.fromhex(row['data'])
        if len(data) != 8:
            raise ValueError('Exact raw bytes required')
        index = tx if row['kind'] == 'TX' else rx
        key = (row['id'], row['ns'])
        if key in index and index[key] != data:
            raise ValueError('Conflicting duplicate raw timestamp')
        index[key] = data
        if (row['kind'] == 'RX' and row['id'] == 0 and data[0]&15 in (1, 2, 3)
                and not (data[1] == 0 and data[2] in (51, 85, 170))):
            feedback[(data[0]&15, row['ns'])] = data
    if active:
        for key in ('feedback', 'output', 'commands'):
            if not contains_ref(audit, spec[key]):
                raise ValueError('Active capture file not bound by physical audit: '+key)
        typed = records(spec['feedback'])
        observations = records(spec['output'])
    else:
        root = Path(spec['source_summary']['path']).parent
        if (Path(spec['recording']['path']) != root/'recording/records.jsonl'
                or Path(spec['commands']['path']) != root/'commands.jsonl'
                or not contains_ref(audit, spec['task_spec'])):
            raise ValueError('Passive recording/task is not the audited capture')
        rows = records(spec['recording'])
        typed = [dict(r['value'], axis=r['axis']) for r in rows if r['kind'] == 'feedback']
        observations = [dict(r['value'], axis=r['axis']) for r in rows
                        if r['kind'] in ('output_position_observation', 'disabled_output_position_observation')]
    offsets, joined = {}, {a: 0 for a in (1, 2, 3)}
    for row in typed:
        a, t = row['axis'], row['receive_time']
        if not go <= t <= go+26.:
            continue
        if not row['absolute_position_valid']:
            raise ValueError('Unregistered absolute coordinate inside source window')
        ns = round(t*1e9)
        matches = [feedback[(a, ns+d)] for d in (-1, 0, 1) if (a, ns+d) in feedback]
        if len(matches) != 1:
            raise ValueError('Typed feedback lacks a unique actual raw frame')
        q, v, tau = decode_feedback(matches[0])
        if abs(q-row['native_position']) > 1e-9 or v != row['velocity'] or tau != row['torque']:
            raise ValueError('Typed/raw native measurement disagreement')
        offset = row['position']-row['native_position']
        if a not in offsets:
            offsets[a] = offset
        # Runtime integrates successive native increments in the registered
        # coordinate. Bound accumulated floating-point rounding; do not fit
        # an offset to the observed trajectory or allow a position-code jump.
        roundoff = 8*(joined[a]+1)*math.ulp(row['position'])
        if abs(row['position']-(q+offsets[a])) > roundoff:
            raise ValueError('Registered epoch changed inside capture; no fitted offset permitted')
        joined[a] += 1
    if set(offsets) != {1, 2, 3} or min(joined.values()) < 2:
        raise ValueError('All three actually registered axes required')
    samples = {}
    for a in (1, 2, 3):
        rows = []
        for (axis, ns), data in sorted(feedback.items(), key=lambda item: item[0][1]):
            if axis != a or not go-.05 <= ns*1e-9 <= go+26.05:
                continue
            q, v, tau = decode_feedback(data)
            rows.append([ns*1e-9-go, q+offsets[a], v, tau, max(data[6:])])
        samples[a] = np.asarray(rows)
    outputs = {1: {}, 3: {}}
    for row in observations:
        a = row['axis']
        if a not in outputs or row.get('valid') is not True or row.get('state', 1) != 1:
            continue
        ns = row['rx_steady']
        if not go-.2 <= ns*1e-9 <= go+26.05:
            continue
        request = bytes([a, 0, 51, 81, 0, 0, 0, 0])
        response = bytes([a, 0, 51, 81])+struct.pack('<I', row['raw_value'])
        if (tx.get((2047, row['tx_steady'])) != request or rx.get((0, ns)) != response
                or not row['tx_steady'] < ns <= row['completed_steady']
                or row['bus_epoch'] != source['static_guard_epoch']
                or struct.unpack('<f', response[4:])[0] != row['output_position']):
            raise ValueError('Independent output81 transaction/epoch does not join')
        if ns in outputs[a] and outputs[a][ns] != row['output_position']:
            raise ValueError('Conflicting independent output values')
        outputs[a][ns] = row['output_position']
    outputs = {a: np.asarray([(ns*1e-9-go, p) for ns, p in sorted(rows.items())])
               for a, rows in outputs.items()}
    plan_path = checked(spec['source_plan'])
    with plan_path.open() as stream:
        plan = list(csv.DictReader(stream))
    fields = ('position', 'velocity', 'kp', 'kd', 'torque')
    if len(plan) != 13001 or any(float(row['time']) != i/500. or int(row['axis']) != 3 for i, row in enumerate(plan)):
        raise ValueError('Complete finite source plan required')
    anchor = int((float(plan[0]['position'])+12.5)*65535/25)
    current_plan = all(all(float(row[k]) == profile.target_at(i, anchor, .3)[k] for k in fields)
                       for i, row in enumerate(plan))
    commands = records(spec['commands'])
    clock = [float(row['time']) for row in plan]
    for command in commands:
        if command['phase'] == 'neutral':
            continue
        if command['source'] != source['source']:
            raise ValueError('Wrong source owner in command history')
        index = bisect.bisect_right(clock, command['sample_elapsed'])-1
        if not 0 <= index < len(plan) or any(command[k] != float(plan[index][k]) for k in fields):
            raise ValueError('Actual source request differs from the declared plan')
    full_input = (source['planned_duration'] == 26. and 26. <= source['actual_duration'] <= 26.004
                  and source['release_trigger'] == go+26.)
    if active:
        if audit['source_plan'] != spec['source_plan']:
            raise ValueError('Actual active audit references another source plan')
        parameters = read(spec['parameters'])
        actual = parent['actual_parameters']
        if set(actual) != set(parameters)|{'timing_trace_file'} or any(actual[k] != v for k, v in parameters.items()):
            raise ValueError('Actual parameter readback differs from selected values')
        replay = read(spec['controller_replay'])
        replay_inputs = read(replay['actual_inputs'])
        replay_ok = (replay.get('passed') is True and
                     contains_ref(replay_inputs, spec['physical_audit']))
        if replay_ok and not contains_ref(replay, spec['parameters']):
            # Existing replay binds actual input and its compiled numeric gains;
            # the parent/physical audit above independently binds all60 values.
            replay_ok = replay.get('result', {}).get('maximum_request_error') == 0
        following = read(spec['following'])
        following_ok = (following.get('passed') is True and
                        contains_ref(following, spec['physical_audit']))
        effort = command_effort_trace([r for r in wire if go-.05 <= r['ns']*1e-9 <= go+26.05], go=go)
    else:
        config = read(spec['task_spec'])
        if config['plan'] != spec['source_plan'] or config['c_source'] != source['source']:
            raise ValueError('Passive source plan/owner differs from audited task')
        parameters, effort, replay_ok, following_ok = None, None, True, True
    # Hash raw contents, not filenames: renaming cannot produce another repeat.
    digest = hashlib.sha256('|'.join(sorted(x['file']['sha256'] for x in spec['wire'])).encode()).hexdigest()
    return dict(id=spec['id'], capture_sha256=digest, go_monotonic=go,
                profile_id=profile.PROFILE_ID if current_plan else 'different_historical_profile',
                samples=samples, output=outputs, a_effort=effort, parameters=parameters,
                evidence=dict(raw_audit=audit_ok, source_tuples=bool(current_plan and full_input),
                              registered_epoch=True, independent_output_lineage=True,
                              normal_stop_and_restore=bool(restored),
                              controller_replay_or_passive_firewall=bool(replay_ok),
                              following_or_passive_stationarity=bool(following_ok)),
                loader_audit=dict(native_typed_joins=joined, registered_offsets=offsets,
                                  current_profile=current_plan, full26_input=full_input,
                                  source_plan=spec['source_plan'], physical_audit=spec['physical_audit'],
                                  restoration_binding=spec['restoration_binding'],
                                  hardware_admission=False))
