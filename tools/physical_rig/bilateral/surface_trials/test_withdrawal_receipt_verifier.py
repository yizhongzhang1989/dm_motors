"""Mutation checks against one completed, independently observed source case."""
import copy
import json
from pathlib import Path
import struct
import sys
import tempfile

from withdrawal_receipt_verifier import FIELDS, sha, verify


def run(case_dir, library, source_cpp):
    case_dir, library = Path(case_dir), Path(library)
    def read(name):
        return json.loads((case_dir / name).read_text())
    spawn, result = read('SPAWN.json'), read('RESULT.json')
    go = next(e['started'] for e in result['events'] if e['type'] == 'START')
    expected = dict(source=spawn['client'], epoch=spawn['epoch'], anchor=spawn['anchor'],
                    clearance=spawn['clearance'], plan_sha256=spawn['plan']['sha256'],
                    kernel_sha256=sha(Path(__file__).with_name('withdrawal_progress_governor.hpp')),
                    source_sha256=sha(source_cpp))
    original = (case_dir / 'receipts.bin').read_bytes()
    raw, targets = read('RAW-OBSERVED.json'), read('TARGETS-OBSERVED.json')
    commands = [json.loads(s) for s in (case_dir / 'commands.jsonl').read_text().splitlines()]
    first = dict(zip(FIELDS, struct.unpack('<6Q8s18d', original[4096:4296])))
    cases = [('unmodified', None)]
    cases += [(key, ('receipt', key, value)) for key, value in [
        ('state', 1), ('revision', 1), ('epoch', first['epoch'] + 1),
        ('index', first['index'] + 1), ('frame_ns', first['frame_ns'] - 1),
        ('alpha', .5), ('progress', .001), ('increment', .001),
        ('position', first['position'] + .001), ('velocity', .001),
        ('kp', first['kp'] + .01), ('bound', .699), ('planning_bound', .699),
        ('final_bound', .699), ('publish_before', go + 26),
    ]]
    cases += [(name, (name,)) for name in ['hole', 'truncated', 'missing_all', 'wrong_header',
              'missing_raw', 'changed_raw', 'missing_target', 'changed_target',
              'duplicate_target', 'missing_command', 'wrong_library_binding', 'wrong_go']]
    rows = []
    with tempfile.TemporaryDirectory(prefix='withdrawal-receipt-test-') as tmp:
        journal = Path(tmp) / 'journal.bin'
        for name, mutation in cases:
            data = bytearray(original)
            raws, observed, logs = copy.deepcopy(raw), copy.deepcopy(targets), copy.deepcopy(commands)
            wanted, start, lib_sha = dict(expected), go, sha(library)
            if mutation:
                kind = mutation[0]
                if kind == 'receipt':
                    values = list(struct.unpack('<6Q8s18d', data[4096:4296]))
                    values[FIELDS.index(mutation[1])] = mutation[2]
                    data[4096:4296] = struct.pack('<6Q8s18d', *values)
                elif kind == 'hole':
                    data[4096:4104] = b'\0' * 8
                elif kind == 'truncated':
                    data = data[:-1]
                elif kind == 'missing_all':
                    data[4096:] = b'\0' * (len(data)-4096)
                elif kind == 'wrong_header':
                    wanted['source'] += '_wrong'
                elif kind == 'missing_raw':
                    raws = [r for r in raws if r['ns'] != first['frame_ns']]
                elif kind == 'changed_raw':
                    for r in raws:
                        if r['ns'] == first['frame_ns']:
                            r['hex'] = '13ffffffffffffff'
                elif kind == 'missing_target':
                    observed = [r for r in observed if r['sequence'] != first['sequence']]
                elif kind == 'changed_target':
                    next(r for r in observed if r['sequence'] == first['sequence'])['velocity'] += .001
                elif kind == 'duplicate_target':
                    observed.append(copy.deepcopy(observed[-1]))
                elif kind == 'missing_command':
                    logs = [r for r in logs if r['sequence'] != first['sequence']]
                elif kind == 'wrong_library_binding':
                    lib_sha = '0' * 64
                elif kind == 'wrong_go':
                    start += .001
            journal.write_bytes(data)
            try:
                answer = verify(journal, wanted, library, lib_sha, raws, observed, logs, start)
                rows.append(dict(case=name, accepted=True, result=answer))
            except ValueError as exc:
                rows.append(dict(case=name, accepted=False, reason=str(exc)))
    passed = rows[0]['accepted'] and all(not row['accepted'] for row in rows[1:])
    return dict(passed=passed, cases=len(rows), rows=rows,
                scope='Offline mutation rejection, not live supervisor admission')


if __name__ == '__main__':
    result = run(*sys.argv[1:])
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result['passed'] else 1)
