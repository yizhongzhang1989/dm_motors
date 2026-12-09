"""Compare compact feedback and validated RID80/81 observations; do not fit mechanics."""
import argparse
import hashlib
import json
from pathlib import Path
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BIN = 25 / 65535


def ref(path):
    path = Path(path)
    return dict(path=str(path.resolve()), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def describe(values):
    if not values:
        return dict(count=0)
    median = statistics.median(values)
    return dict(count=len(values), median=median, minimum=min(values), maximum=max(values),
                median_absolute_deviation=statistics.median(abs(v - median) for v in values))


def analyze(directory):
    rows = [json.loads(line) for line in (directory / 'workers/monitor.jsonl').read_text().splitlines()]
    audit = json.loads((directory / 'RAW-AUDIT001.json').read_text())
    assert audit['passed']
    sensor_audit = json.loads((directory / 'SENSOR-AUDIT001.json').read_text())
    assert sensor_audit['passed']
    typed = json.loads((directory / 'PAIRED-OBSERVATIONS001.json').read_text())['samples']
    decisions = [x['data'] for x in rows if x['kind'] == 'adaptive_decision']
    start = decisions[0][1]
    release = next(x for x in decisions if x[8] == 4)
    release_at = release[1] - start
    stop_at = decisions[-1][1] - start
    windows = dict(baseline=(0, .045), before_release=(release_at - .05, release_at - .004),
                   settled=(release_at + .11, stop_at - .01))
    signals, sensors = {}, {}
    for axis in (1, 3):
        sensors[str(axis)] = {}
        for kind, field in (('native', 'q'), ('motor_register_reply', 'value'), ('output_register_reply', 'value')):
            selected = [x for x in rows if x['kind'] == kind and x['axis'] == axis]
            if kind == 'native':
                samples = [(x['ns'] * 1e-9 - start, x[field]) for x in selected]
            else:
                rid = 80 if kind == 'motor_register_reply' else 81
                samples = [(x['rx'] * 1e-9 - start, x['value']) for x in typed
                           if x['axis'] == axis and x['rid'] == rid and x['valid']]

            bands = {name: describe([q for t, q in samples if lo <= t < hi])
                     for name, (lo, hi) in windows.items()}
            assert all(x['count'] >= 1 for x in bands.values())
            origin = bands['baseline']['median']
            for band in bands.values():
                band['median_delta_rad'] = band['median'] - origin
                band['fewer_than_three_samples'] = band['count'] < 3
            sensors[str(axis)][kind] = bands
            signals[(axis, kind)] = [(t, q - origin) for t, q in samples]
    summary = dict(trial=directory.name, audit=ref(directory / 'RAW-AUDIT001.json'),
                   sensor_audit=ref(directory / 'SENSOR-AUDIT001.json'),
                   invalid_typed_observations=len(sensor_audit['invalid_observations']),
                   release_tick=release[0], release_s=release_at, peak_requested_torque=audit['pulse_peak'],
                   full_loading_window=release[0] == 195, windows_s=windows, sensors=sensors,
                   identified_friction=False, identified_compliance=False,
                   timing='Host receipt times, alternating80/81 rather than simultaneous samples; device sampling times unknown.',
                   uncertainty='Native grid25/65535rad. Each sensor uses its own baseline. Phase counts and MAD are descriptive; small windows and unknown sampling times do not establish accuracy, confidence intervals, stiffness or friction.')
    evidence = []
    for axis, index in ((1, 2), (3, 5)):
        initial = decisions[0][index + 1]
        for row in rows:
            if row['kind'] != 'native' or row['axis'] != axis:
                continue
            at = row['ns'] * 1e-9
            if decisions[0][index] <= at <= release[1]:
                position = abs(row['q'] - initial) >= 4 * BIN
                velocity = abs(row['v']) >= 200 / 4095
                if position or velocity:
                    evidence.append(dict(axis=axis,relative_s=at-start,position=row['q'],velocity=row['v'],position_threshold=position,velocity_threshold=velocity))
    summary['threshold_evidence_before_release'] = sorted(evidence,key=lambda x:x['relative_s'])
    return summary, signals, decisions, rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('figure', type=Path)
    parser.add_argument('trials', nargs='+', type=Path)
    args = parser.parse_args()
    assert not args.output.exists() and not args.figure.with_suffix('.png').exists()
    fig, axes = plt.subplots(4, len(args.trials), figsize=(6 * len(args.trials), 12),
                             squeeze=False, sharex='col', constrained_layout=True)
    summaries = []
    for column, trial in enumerate(args.trials):
        summary, signals, decisions, rows = analyze(trial)
        summaries.append(summary)
        start = decisions[0][1]
        release = summary['release_s']
        stop = decisions[-1][1] - start
        title = 'Full loading window' if summary['full_loading_window'] else 'Early diagnostic latch'
        axes[0, column].set_title(f'{trial.name.split("-")[0]}: {title}')
        axes[0, column].step([d[1] - start for d in decisions], [d[9] for d in decisions],
                             where='post', color='#ae462d', label='Requested C pulse')
        axes[0, column].set_ylabel('Requested torque (N m)')
        axes[0, column].set_ylim(-.01, .38)
        for kind, color, label in [('native', '#3569a8', 'Motor-side native'),
                                    ('motor_register_reply', '#468d51', 'Motor encoder RID80'),
                                    ('output_register_reply', '#b55a25', 'Output encoder RID81')]:
            selected = [(t, q * 1000) for t, q in signals[(3, kind)] if -.015 <= t <= stop + .04]
            t, q = zip(*selected)
            if kind == 'native':
                axes[1, column].step(t, q, where='post', color=color, label=label)
            else:
                axes[1, column].plot(t, q, '.-', markersize=3, linewidth=.65, color=color, label=label)
        axes[1, column].axhspan(-BIN * 1000, BIN * 1000, color='#3569a8', alpha=.08,
                               label='±1 native position grid')
        axes[1, column].set_ylabel('C displacement (mrad)')
        axes[1, column].set_ylim(-1.8, .8)
        for kind, color, label in [('native', '#3569a8', 'Compact motor-side'),
                                    ('motor_register_reply', '#468d51', 'Motor encoder RID80'),
                                    ('output_register_reply', '#b55a25', 'Output encoder RID81')]:
            selected = [(t, q * 1000) for t, q in signals[(1, kind)] if -.015 <= t <= stop + .04]
            times, values = zip(*selected)
            axes[2, column].plot(times, values, '.-', markersize=3, linewidth=.7, color=color, label=label)
        axes[2, column].set_ylabel('A displacement (mrad)')
        axes[2, column].set_ylim(-.8, .8)
        for axis, color in [(1, '#468d51'), (3, '#3569a8')]:
            selected = [x for x in rows if x['kind'] == 'native' and x['axis'] == axis
                        and -.015 <= x['ns'] * 1e-9 - start <= stop + .04]
            axes[3, column].plot([x['ns'] * 1e-9 - start for x in selected], [x['v'] for x in selected],
                                 '.', markersize=2, color=color, label=('A' if axis == 1 else 'C') + ' raw velocity')
        for sign in (-1, 1):
            axes[3, column].axhline(sign * 200 / 4095, color='#b55a25', linestyle=':', linewidth=.8)
        axes[3, column].set_ylabel('Raw velocity (rad/s)')
        axes[3, column].set_ylim(-.11, .11)
        axes[3, column].set_xlabel('Time from first decision (s)')
        for ax in axes[:, column]:
            ax.axvline(release, color='#333333', linestyle='--', linewidth=.8, label='Force release')
            ax.set_xlim(-.015, .79)
            ax.grid(alpha=.2)
            ax.legend(fontsize=7, loc='lower left')
    fig.suptitle('Finite diagnostic: compact feedback plus paired encoder reads\nRaw receipt times; no calibrated mechanical parameter claim', fontsize=13)
    args.figure.parent.mkdir(parents=True, exist_ok=True)
    for extension in ('.png', '.svg'):
        fig.savefig(args.figure.with_suffix(extension), dpi=160)
    plt.close(fig)
    with args.output.open('x') as stream:
        json.dump(dict(source=ref(__file__), trials=summaries, model_fitted=False,
                       figures=[ref(args.figure.with_suffix(e)) for e in ('.png', '.svg')]), stream, indent=2)
    print(json.dumps(summaries))


if __name__ == '__main__':
    main()
