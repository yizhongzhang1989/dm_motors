"""Independent saved-evidence boundary for a disabled completion-witness startup."""

from bisect import bisect_right


def audit_startup(result, rows, parent_started_ns=None):
    """Retain every row; only proven pre-READY disabled polls may exceed 20 ms.

    This verifies recorded host evidence. Raw bus joins, motor state, control
    contexts and the actual release deadlines remain separate mandatory audits.
    """
    assert result['passed'] and len(rows) == result['count'] and rows
    ready = round(result['ready'] * 1e9)
    boot = round(result['boot'] * 1e9)
    if parent_started_ns is not None:
        assert type(parent_started_ns) is int and parent_started_ns > ready
    assert 0 < ready - boot < 8_000_000_000
    times = [r['at'] for r in rows]
    assert all(type(t) is int for t in times)
    assert all(a < b for a, b in zip(times, times[1:]))
    statuses = result['status']
    status_times = [r['at'] for r in statuses]
    assert statuses and all(type(t) is int for t in status_times)
    assert all(a < b for a, b in zip(status_times, status_times[1:]))
    for row in statuses:
        v = row['value']
        assert v['epoch'] == result['epoch'] and v['ready']
        assert not v['error'] and v['observer_dropped'] == 0
    prefix_ages, live_ages = [], []
    for i, row in enumerate(rows):
        v = row['value']; f = v['frame']; end = v['send_completed_steady']
        assert v['epoch'] == result['epoch']
        assert i == 0 or v['dispatch_id'] == rows[i-1]['value']['dispatch_id'] + 1
        assert 0 < v['selected_steady'] <= v['send_started_steady'] <= f['received_steady'] <= end <= row['at']
        age = row['at'] - end
        if row['at'] < ready:
            assert not v['context']['present'], 'Control context before READY'
            assert f['can_id'] == 2047 and f['length'] == 8
            assert not any(f[k] for k in ('extended', 'rtr', 'error', 'fd', 'brs'))
            d = f['data']
            assert len(d) == 8 and d[0] in (1, 2, 3) and d[1:] == [0, 204, 0, 0, 0, 0, 0], 'Non-disabled poll before READY'
            prefix_ages.append(age)
        else:
            assert age < 20_000_000, 'Post-READY completion age'
            live_ages.append(age)
    assert prefix_ages and live_ages
    assert sum(bool(r['value']['context']['present']) for r in rows) == result['typed_count']
    proof = result['startup_poll_proof']
    assert proof['columns'] == ['at_ns', 'count', 'last_completed_ns', 'status_at_ns']
    trace = proof['rows']
    assert 1 <= len(trace) <= proof['capacity'] == 8192
    assert all(len(v) == 4 and type(v[0]) is int and type(v[1]) is int for v in trace)
    assert all(a[0] < b[0] for a, b in zip(trace, trace[1:]))
    stable = result['startup_stability']
    assert stable['boot_ns'] == boot
    assert stable['required_stable_ns'] == 250_000_000 and stable['freshness_ns'] == 20_000_000
    assert stable['ready_deadline_ns'] == boot + 8_000_000_000
    assert trace[-1][0] == stable['ready_ns'] == stable['last_poll_ns']
    assert 0 <= ready - trace[-1][0] < 20_000_000
    selected = []
    for now, count, last, status in trace:
        assert boot <= now <= ready
        assert count == bisect_right(times, now), 'Poll completion count differs from saved callbacks'
        assert last == (None if count == 0 else rows[count-1]['value']['send_completed_steady'])
        sn = bisect_right(status_times, now)
        assert status == (None if sn == 0 else status_times[sn-1]), 'Poll status differs from saved callbacks'
        if now >= stable['stable_since_ns']:
            selected.append((now, count, last, status))
            assert count >= 30 and last is not None and 0 <= now-last < 20_000_000
            assert status is not None and 0 <= now-status < 2_000_000_000
    assert selected and selected[0][0] == stable['stable_since_ns']
    assert selected[-1][0] - selected[0][0] >= 250_000_000
    assert all(b[0]-a[0] < 20_000_000 for a, b in zip(selected, selected[1:])), 'Unobserved readiness gap'
    assert 0 <= ready-selected[-1][2] < 20_000_000
    assert 0 <= ready-selected[-1][3] < 2_000_000_000
    return dict(passed=True, ready_ns=ready, prefix_disabled_polls=len(prefix_ages),
                post_READY_records=len(live_ages), all_records_retained=len(rows),
                max_prefix_age_ms=max(prefix_ages)*1e-6,
                max_post_READY_age_ms=max(live_ages)*1e-6,
                verified_window_ns=selected[-1][0]-selected[0][0],
                verified_window_polls=len(selected), parent_started_ns=parent_started_ns)
