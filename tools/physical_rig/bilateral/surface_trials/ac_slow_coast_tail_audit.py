"""Additional planned-stop audit through both complete disabled tails.

This supplements, never replaces, the strict actual raw/native submission
audit. Reported compact feedback is quantized and is not device sample time.
"""
from bisect import bisect_right
import math
from ac_independent_actual_audit import mit
from ac_raw_capture_audit import match_window


def require(ok, message):
    if not ok:
        raise ValueError(message)


def observer_off(axis, proof, samples, compact, fds):
    """Bind each observer's first eligible pair after its own abort fence."""
    fence = proof['fence']
    eligible_fd = [t for t in fds if t >= fence]
    require(eligible_fd and abs(eligible_fd[0]-proof['fd']) < 2e-9,
            'Observer FD differs from first raw FD after own fence')
    eligible = []
    for r in samples:
        t = r['receive_time']; ns = round(t*1e9)
        status = next((compact[(axis,ns+d)] for d in (-1,0,1) if (axis,ns+d) in compact), None)
        if (t > fence and t >= proof['fd'] and r['feedback_count'] > proof['count']
                and status == 0 and not r['target_active']):
            eligible.append(r)
    require(eligible and abs(eligible[0]['receive_time']-proof['matched']['receive_time']) < 2e-9
            and eligible[0]['feedback_count'] == proof['matched']['feedback_count'],
            'Observer off differs from its first eligible raw/typed acquisition')
    return eligible[0]['receive_time']


def physical_samples(samples, commands, origin, direction, first_off, lo, hi):
    """Check every supplied paired sample, including after the trigger/off."""
    times = [r[0] for r in commands]
    peaks = dict(speed=0., travel=0., torque=0., full_effort=0.)
    checked = effort_checked = 0
    for row in samples:
        t = row['receive_time']
        if not lo <= t <= hi:
            continue
        values = dict(speed=abs(row['velocity']), torque=abs(row['torque']),
                      travel=abs(row['position']-origin))
        for key, limit in [('speed', .5), ('travel', .2), ('torque', .8)]:
            value = values[key]
            require(math.isfinite(value) and value <= limit, 'Coast '+key+' boundary')
            peaks[key] = max(peaks[key], value)
        checked += 1
        # first_off must come from matching raw status0 and typed inactive.
        # An emergency marker or host target flag never shortens this window.
        if first_off is not None and t < first_off:
            i = bisect_right(times, t)-1
            require(i >= 0 and 0 <= t-times[i] < .020,
                    'Coast output lacks fresh preceding raw tuple')
            d = commands[i][1]
            effort = d[2]*(d[0]-row['native_position']) + d[3]*(d[1]-direction*row['velocity'])+d[4]
            require(math.isfinite(effort) and abs(effort) <= .8, 'Coast full P+D+FF boundary')
            peaks['full_effort'] = max(peaks['full_effort'], abs(effort))
            effort_checked += 1
    require(checked > 0, 'No protected coast samples')
    return dict(samples=checked, full_effort_samples=effort_checked, peaks=peaks,
                interval=[lo, hi], effort_end=first_off)


def audit(config, parent, monitor, wire, feedback):
    from ac_planned_coast_stop import SPEC
    stop = parent.get('planned_stop')
    require(config.get('planned_coast_stop') == SPEC and stop is not None
            and stop['spec'] == SPEC, 'Missing frozen planned stop')
    require(not parent['completed'] and not monitor['success']
            and 'PlannedJointStop' in parent['failure']
            and parent['proof']['failure'] == parent['failure'],
            'Planned diagnostic has unrelated failure or false normal success')
    trigger = stop['triggered_at']; deadline = stop['C_start']+SPEC['elapsed']
    require(stop['deadline'] == deadline and deadline <= trigger <= deadline+.004
            and abs(stop['A_start']-stop['C_start']) <= .004,
            'Planned diagnostic clock binding')
    for report in (parent, monitor):
        proof = report['proof']
        require(proof['a']['start'] == stop['A_start']
                and proof['c']['plan_started'] == stop['C_start']
                and proof['emergency'] >= trigger
                and all(e['time'] >= trigger for e in proof['events'] if e['type']=='FAILURE'),
                'Earlier independent failure or inconsistent start')
        require(not report['cleanup_errors'] and not report['closure']['errors'], 'Observer cleanup failure')
    lo = min(parent['proof']['a']['enable'], parent['proof']['c']['enable_fence'])
    hi = max(p['proof']['off']['tail_finished'] for p in (parent, monitor))
    coverage = match_window(wire, feedback, lo, hi)
    compact = {}; commands = {a: [] for a in (1, 2, 3)}
    fds = {a: [] for a in commands}; fcs = {a: [] for a in commands}
    for row in wire:
        raw=bytes.fromhex(row['data_hex']); axis=row['can_id']; t=row['received_steady']*1e-9
        if row['kind']=='TX' and axis in commands:
            require(row['length']==8 and not any(row[k] for k in ('fd','error','extended','rtr')),
                    'Malformed motor TX')
            if raw==b'\xff'*7+b'\xfd': fds[axis].append(t)
            elif raw==b'\xff'*7+b'\xfc': fcs[axis].append(t)
            else: commands[axis].append((t, mit(row['data_hex'])[1]))
        if (row['kind']=='RX' and axis==0 and len(raw)==8 and raw[0]&15 in commands
                and not (raw[1]==0 and raw[2] in (0x33,0x55,0xaa))):
            compact[(raw[0]&15, row['received_steady'])] = raw[0]>>4
    require(not commands[2] and not fcs[2], 'B target or enable')
    require(all(fds[a] for a in commands) and len(fcs[1])==len(fcs[3])==1, 'Missing FD or invalid enable count')
    for a in commands:
        require(not any(t>fds[a][0] for t,_ in commands[a])
                and not any(t>fds[a][0] for t in fcs[a]), 'Output or enable after first FD')
    first = min(fds[1][0], fds[3][0])
    require(trigger <= first <= deadline+.005 and abs(fds[1][0]-fds[3][0]) <= .050,
            'Raw FD outside modeled clock/separation bounds')
    axes = {}; paired = set()
    for a in commands:
        samples=sorted((r for r in feedback if r['axis']==a), key=lambda r:r['receive_time'])
        off=None
        for r in samples:
            t=r['receive_time']; ns=round(t*1e9)
            key=next(((a,ns+d) for d in (-1,0,1) if (a,ns+d) in compact), None)
            if key is not None:
                paired.add(key)
                status=compact[key]
                if t>=fds[a][0] and status==0 and not r['target_active'] and off is None: off=t
                if lo <= t <= hi:
                    require(status in (0,1) and (a!=2 or status==0), 'Unexpected raw motor status')
                    if off is not None: require(status==0 and not r['target_active'], 'Reenabled after matched off')
        require(off is not None and 0 <= off-fds[a][0] <= .050, 'Missing bounded raw/typed off')
        observed_off={name:observer_off(a, report['proof']['off']['axes'][str(a)],
                                       samples, compact, fds[a])
                      for name,report in [('parent',parent),('monitor',monitor)]}
        start = min(stop['A_start'], stop['C_start'])
        axes[str(a)]=physical_samples(samples, commands[a], config['origins'][str(a)],
            config['identities'][str(a)]['direction'], off if a!=2 else None, start, hi)
        axes[str(a)].update(first_fd=fds[a][0], first_off=off, observer_off=observed_off)
    require(all(key in paired for key in compact if lo <= key[1]*1e-9 <= hi),
            'Raw compact acquisition missing from typed recording')
    tails={}
    for name, report in [('parent',parent),('monitor',monitor)]:
        o=report['proof']['off']
        require(o['failure'] is None and o['tail_finished']-o['tail_started'] >= 2., 'Incomplete off tail')
        tail=match_window(wire, feedback, o['tail_started'], o['tail_finished'])
        require(all(v['all_disabled'] for v in tail['axes'].values()), 'Tail not fully disabled')
        tails[name]=tail
    return dict(passed=True, planned_stop=stop, coverage=coverage, axes=axes, tails=tails,
                normal_completion=False, release_stability_qualified=False,
                scope='Physical limits through complete joint-off tails; full compact-native P+D+FF until each matched off. Exact source prefix and strict hardware native-query audit are separately required.')
