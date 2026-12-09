"""Finite read-only reference acquisition before enabling a connected rig.

The median is frozen before enable. The original one-code entry tolerance is
unchanged. API readbacks are reported encoder values, not independent motion
truth; this module neither enables a motor nor writes a register.
"""
import json
import math
from pathlib import Path
import statistics
import struct
import time
from urllib.request import Request, urlopen

BIN = 25 / 65535
SAMPLES = 32
PERIOD = .05
MAX_DURATION = 20.
PORTS = {1: 8081, 3: 8088}


def summarize(rows, origins):
    if set(origins) != {1, 3} or len(rows) != SAMPLES:
        raise ValueError('Exactly 32 paired A/C samples and both origins required')
    values = {axis: {80: [], 81: []} for axis in PORTS}
    seen = {axis: set() for axis in PORTS}
    for index, row in enumerate(rows):
        if row['index'] != index or set(row['axes']) != {'1', '3'}:
            raise ValueError('Ordered paired samples required')
        for axis in PORTS:
            ops = row['axes'][str(axis)]['operations']
            if [x['address'] for x in ops] != [80, 81]:
                raise ValueError('Only native80 and output81 readbacks accepted')
            for op in ops:
                final = op['polls'][-1]['reply']
                if (type(op['operation_id']) is not int or op['operation_id'] <= 0
                        or op['operation_id'] in seen[axis] or not final['success']
                        or final['state'] != 1 or final['address'] != op['address']
                        or final['message'] != 'fresh register readback'
                        or final['raw_value'] != op['raw']):
                    raise ValueError('Unique fresh matching readbacks required')
                seen[axis].add(op['operation_id'])
                value = struct.unpack('<f', struct.pack('<I', op['raw']))[0]
                if not math.isfinite(value) or value != op['value']:
                    raise ValueError('Finite exact float32 readback required')
                values[axis][op['address']].append(value)
    axes = {}
    for axis, addresses in values.items():
        motor, output = addresses[80], addresses[81]
        if (not math.isfinite(origins[axis]) or max(motor) - min(motor) > BIN
                or max(abs(v - origins[axis]) for v in motor) > BIN):
            raise ValueError('Disabled native80 pose or span exceeds one code')
        half_delta = abs(statistics.median(output[:16]) - statistics.median(output[16:]))
        if max(output) - min(output) > 4 * BIN or half_delta > BIN:
            raise ValueError('Disabled output81 reference is unstable')
        reference = statistics.median(output)
        axes[str(axis)] = dict(
            reference_81=reference, motor80_median=statistics.median(motor),
            motor80_span=max(motor) - min(motor), output81_span=max(output) - min(output),
            split_half_median_difference=half_delta,
            samples_within_entry_tolerance=sum(abs(v-reference) <= BIN for v in output),
            output81_minimum=min(output), output81_maximum=max(output),
        )
    return dict(axes=axes, native_entry={a: dict(position=v['reference_81'], tolerance=BIN)
                                      for a, v in axes.items()})


def collect(destination, support, all_off, origins):
    """Use the caller's exclusive evidence writer and current all-off verifier."""
    destination = Path(destination)
    destination.mkdir()
    rows, checks = [], []
    read_requests = 0
    passed, problem, summary = False, None, None
    before = all_off()
    support.write(destination/'BEFORE.json', before)
    started = time.monotonic()
    try:
        for index in range(SAMPLES):
            if time.monotonic() - started > MAX_DURATION:
                raise TimeoutError('Disabled reference acquisition exceeded twenty seconds')
            if index % 4 == 0:
                checks.append(all_off())
            sample_started = time.monotonic()
            row = dict(index=index, started=sample_started, axes={})
            for axis, port in PORTS.items():
                body = {'addresses': [80, 81]}
                support.write(destination/f'READ-{index:02d}-{axis}-INTENT.json',
                              dict(at=time.monotonic(), port=port,
                                   path='/api/registers', body=body))
                request = Request(f'http://127.0.0.1:{port}/api/registers',
                                  data=json.dumps(body).encode(),
                                  headers={'Content-Type': 'application/json'})
                read_requests += 1
                with urlopen(request, timeout=4.) as response:
                    reply = json.load(response)
                ids = reply['operation_ids']
                if len(ids) != 2 or len(set(ids)) != 2:
                    raise ValueError('Two distinct read operations required')
                axis_row = dict(reply=reply, operations=[])
                row['axes'][str(axis)] = axis_row
                for address, operation in zip((80, 81), ids):
                    if type(operation) is not int or operation <= 0:
                        raise ValueError('Invalid read operation ID')
                    deadline, polls = time.monotonic() + 2., []
                    while True:
                        at = time.monotonic()
                        with urlopen(f'http://127.0.0.1:{port}/api/operations/{operation}',
                                     timeout=4.) as response:
                            value = json.load(response)
                        polls.append(dict(started=at, received=time.monotonic(), reply=value))
                        if not value['success'] or value['address'] != address:
                            raise ValueError('Read operation identity or success differs')
                        if value['state'] == 1:
                            decoded = struct.unpack('<f', struct.pack('<I', value['raw_value']))[0]
                            axis_row['operations'].append(dict(
                                address=address, operation_id=operation, raw=value['raw_value'],
                                value=decoded, polls=polls))
                            break
                        if value['state'] != 0 or time.monotonic() >= deadline:
                            raise TimeoutError('Fresh disabled readback not completed')
                        time.sleep(.005)
                support.write(destination/f'READ-{index:02d}-{axis}-RESULT.json', axis_row)
            row['finished'] = time.monotonic()
            rows.append(row)
            remaining = sample_started + PERIOD - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
        summary = summarize(rows, origins)
        if time.monotonic() - started > MAX_DURATION:
            raise TimeoutError('Completed reference acquisition exceeded twenty seconds')
        passed = True
    except BaseException as error:
        problem = repr(error)
        raise
    finally:
        after_error = None
        try:
            after = all_off()
            support.write(destination/'AFTER.json', after)
            after_ref = support.ref(destination/'AFTER.json')
        except BaseException as error:
            passed = False
            after_error = repr(error)
            after_ref = None
        result = dict(
            passed=passed, source=support.ref(__file__), started=started,
            finished=time.monotonic(), rows=rows, during_alloff_checks=checks,
            before=support.ref(destination/'BEFORE.json'), after=after_ref, after_error=after_error,
            origins_native80=origins, summary=summary, script_read_requests=read_requests,
            script_enable_requests=0, script_write_requests=0, problem=problem,
            scope=__doc__, immutable_before_enable=True,
        )
        support.write(destination/'RESULT.json', result)
        if after_error is not None:
            raise RuntimeError('Disabled reference final all-off check failed: ' + after_error)
    return result
