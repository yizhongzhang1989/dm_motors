"""Read-only diagnosis of a retained B contact-window failure and fault STOP."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess


def ref(path):
    path = Path(path).resolve()
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def read(path):
    return json.loads(Path(path).read_text())


def rows(path):
    with Path(path).open() as stream:
        for line in stream:
            yield json.loads(line)


def compact(row, axis):
    b = bytes.fromhex(row['data_hex'])
    return (row['kind'] == 'RX' and row['can_id'] == 0 and len(b) == 8
            and b[0] & 15 == axis
            and not (b[0] == axis and b[1] == 0 and b[2] in (0x33, 0x55, 0xaa)))


REPLAY = r'''
#include "b_contact_window.hpp"
#include <iostream>
#include <vector>
struct Frame {uint64_t received_steady{};unsigned can_id{},channel{},length{8};
 bool extended{},rtr{},error{},fd{},brs{};std::vector<uint8_t> data;};
int main() {
 surface_research::BContactWindow w(1,"recorded",true);
 char op;uint64_t now,ns,delivery;unsigned count=0;std::string hex;
 while(std::cin>>op) {
  if(op=='R') {
   std::cin>>ns>>delivery>>hex;Frame f;f.received_steady=ns;
   for(unsigned i=0;i<16;i+=2)f.data.push_back(std::stoul(hex.substr(i,2),nullptr,16));
   if(!w.observe(f,delivery,1,"recorded"))return 2;
  } else {
   std::cin>>now;
   try {auto d=w.decision(now,1,"recorded");
    if(op=='F')return 3;
    uint64_t last,age,gap;unsigned samples,maximum,mask;
    std::cin>>last>>age>>gap>>samples>>maximum>>mask;
    if(d.last_ns!=last || d.age_ns!=age || d.maximum_gap_ns!=gap ||
       d.samples!=samples || d.maximum_code!=maximum || d.coverage_failure_mask!=mask)return 4;
   }catch(const std::exception& e) {
    if(op!='F' || std::string(e.what())!="B_contact_fresh_causal_window_required")return 5;
   }
   ++count;
  }
 }
 std::cout<<count<<"\n";
}
'''


def audit(trial, source, output):
    c = trial / 'capture'
    summary = read(c / 'producer-summary.json')
    rejection = summary['guard_rejection']
    reason = 'B_contact_fresh_causal_window_required'
    assert summary['success'] is False and summary['reason'] == rejection['reason'] == reason
    assert rejection['unpublished'] and rejection['stage'] == 'check_guard'
    # The failed decision occurs after the tick's sampled elapsed time and before
    # its exception record. Neither endpoint is claimed as the exact decision time.
    lower = summary['started'] + rejection['elapsed']
    upper = rejection['at']
    contact = [r for r in rows(c / 'B-contact.jsonl') if r['kind'] == 'B_raw']
    commands = list(rows(c / 'commands.jsonl'))
    decisions = [r['contact_recovery']['position_decision'] for r in commands
                 if r.get('contact_recovery', {}).get('position_decision') is not None]
    last = contact[-1]
    assert lower <= upper and last['delivery_ns'] / 1e9 < lower
    assert lower - last['ns'] / 1e9 >= .006
    wire = list(rows(c / 'data/wire.jsonl'))
    b_rx = sorted((r for r in wire if compact(r, 2)), key=lambda r: r['received_steady'])
    before = [r for r in b_rx if r['received_steady'] / 1e9 <= lower][-1]
    after = next(r for r in b_rx if r['received_steady'] / 1e9 > upper)
    assert before['received_steady'] == last['ns'] and before['data_hex'] == last['frame_hex']
    assert not any(lower < r['received_steady'] / 1e9 <= upper for r in b_rx)
    b_tx = sorted((r for r in wire if r['kind'] == 'TX' and r['can_id'] == 2
                   and not r['data_hex'].startswith('ffffffffffffff')), key=lambda r: r['received_steady'])
    tx_right = next(r for r in b_tx if r['received_steady'] > before['received_steady'])
    tx_left = [r for r in b_tx if r['received_steady'] < tx_right['received_steady']][-1]
    assert tx_right['received_steady'] < after['received_steady']
    # Replay actual source receipts and decision times through the exact original
    # C++ header. This is computation only; epoch/token identity is checked above
    # the window by the original program and is not a new hardware qualification.
    events = [(r['delivery_ns'], 'R %d %d %s' % (r['ns'], r['delivery_ns'], r['frame_hex'])) for r in contact]
    for d in decisions:
        events.append((d['decision_ns'], 'D ' + ' '.join(str(d[k]) for k in
                       ('decision_ns', 'last_ns', 'age_ns', 'maximum_gap_ns', 'samples', 'maximum_code', 'coverage_failure_mask'))))
    for t in (lower, upper):
        events.append((round(t * 1e9), 'F ' + str(round(t * 1e9))))
    output.mkdir(exist_ok=False)
    replay_cpp = output / 'replay.cpp'; replay_cpp.write_text(REPLAY)
    replay_input = output / 'replay.txt'; replay_input.write_text('\n'.join(s for _, s in sorted(events)) + '\n')
    binary = output / 'replay'
    command = ['/usr/bin/g++', '-std=c++17', '-O2', '-I', str(source), str(replay_cpp), '-o', str(binary)]
    build = subprocess.run(command, capture_output=True, text=True, timeout=60)
    assert build.returncode == 0, build.stderr
    run = subprocess.run([str(binary)], input=replay_input.read_text(), capture_output=True, text=True, timeout=10)
    assert run.returncode == 0 and int(run.stdout) == len(decisions) + 2, (run.returncode, run.stdout, run.stderr)
    parent = read(c / 'result.json'); monitor = read(c / 'monitor-result.json')
    needed, matched = {}, {}
    for role, proof in [('parent', parent['parent_disabled_proof']), ('monitor', monitor['disabled_proof'])]:
        assert proof['failure'] is None and proof['duration'] >= 2 and len(proof['axes']) == 3
        for a, v in proof['axes'].items():
            assert lower <= v['fd'] <= v['matched']['raw']['receive_time'] <= lower + .040
            needed[(role, a, 'TX')] = (v['fd'], 'fffffffffffffffd')
            needed[(role, a, 'RX')] = (v['matched']['raw']['receive_time'], v['matched']['raw']['data_hex'])
    for r in wire:
        for key, (t, data) in needed.items():
            if (r['kind'] == key[2] and abs(r['received_steady']/1e9-t) < 1e-7
                    and r['data_hex'] == data and (key[2] != 'TX' or r['can_id'] == int(key[1]))):
                matched[key] = r
    assert len(matched) == 12 and parent['parent_stop_confirmed'] and monitor['stop_confirmed']
    assert not parent['cleanup_errors'] and not parent['parent_passive_errors']
    assert parent['lease_retirement']['success'] and monitor['lease_retirement']['success']
    assert upper < commands[-1]['monotonic_before'] < monitor['failure']['time']
    states = [r for r in rows(c / 'data/state.jsonl') if r['axis'] == 2 and lower-.020 <= r['host_time'] <= upper+.010]
    state_keys = ('host_time', 'control_cycle_count', 'period_ms', 'max_period_ms', 'deadline_misses', 'accepted_target_sequence', 'applied_target_sequence')
    timing = read(c / 'thread-timing/RESULT.json')
    packed = list(struct.iter_unpack('<15Q', (c / 'thread-timing/samples.bin').read_bytes()))
    assert timing['rows'] == len(packed) and timing['error'] is None
    timing_rows = [r for r in packed if tx_left['received_steady']-.002e9 <= r[0] <= tx_right['received_steady']+.002e9]
    baseline = read(trial / 'startup/completed/COMPLETED.json')
    policies = baseline['thread_policies']['B']
    assert all(v['policy'] == 0 and v['priority'] == 0 for v in policies.values())
    evidence = [c/'producer-summary.json', c/'B-contact.jsonl', c/'commands.jsonl', c/'data/wire.jsonl',
                c/'data/state.jsonl', c/'data/targets.jsonl', c/'result.json', c/'monitor-result.json',
                c/'thread-timing/RESULT.json', c/'thread-timing/samples.bin',
                trial/'startup/completed/COMPLETED.json', source/'b_contact_window.hpp', source/'plan_stream.cpp']
    result = dict(audit_complete=True, trial=trial.name, trial_passed=False, source=ref(__file__),
        evidence=[ref(p) for p in evidence], first_failure=reason,
        failure_decision_interval_s=[lower, upper], B_age_interval_ms=[(t-last['ns']/1e9)*1000 for t in (lower,upper)],
        source_last_B=last, wire_before=before, wire_after=after,
        B_raw_gap_ms=(after['received_steady']-before['received_steady'])/1e6,
        B_TX_gap_ms=(tx_right['received_steady']-tx_left['received_steady'])/1e6,
        B_TX_pair=[tx_left,tx_right], B_driver_states=[{k:r[k] for k in state_keys}for r in states],
        B_all_threads_ordinary=True, B_thread_policies=policies,
        main_thread_timing_rows=timing_rows,
        main_thread_timing_scope='B sampled main thread is not the separate B control thread; counters do not prove control-thread scheduling causality.',
        replay=dict(passed=True, successful_recorded_decisions=len(decisions), rejected_failure_interval_endpoints=2,
                    header=ref(source/'b_contact_window.hpp'), source=ref(replay_cpp), input=ref(replay_input), binary=ref(binary)),
        neutral_published_at=commands[-1]['monotonic_before'], monitor_failure=monitor['failure'],
        raw_stop_matches=12, max_matched_RX_since_failure_interval_start_ms=max(v[0]-lower for k,v in needed.items() if k[2]=='RX')*1000,
        stop_frames=[dict(role=k[0], axis=k[1], kind=k[2], frame=v)for k,v in matched.items()],
        disabled_tails_s=[parent['parent_disabled_proof']['duration'],monitor['disabled_proof']['duration']],
        fault_stop_and_original_retirement_passed=True, normal_cycle_credit=0, matrix_credit=0,
        conclusion='Original source freshness guard correctly refused publication; B raw RX and TX gaps and driver-cycle delay corroborate loss before source delivery. Exact B control-thread delay mechanism remains unmeasured.',
        next_work='Identify B control/feedback/target threads and timing using disabled software diagnostics; preserve the 6ms gate and original STOP/force limits. No blind hardware retry.')
    with (output/'REVIEW.json').open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False); stream.write('\n')
    return ref(output/'REVIEW.json')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trial', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(audit(args.trial.resolve(), args.source.resolve(), args.output.resolve())))
