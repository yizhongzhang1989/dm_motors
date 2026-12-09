"""Compare the proposed one-shot trigger to independent saved-history scans.

Read-only: no ROS, motor I/O, or qualification of live trigger-to-zero timing.
"""
import argparse
import json
from pathlib import Path

from contact_release_trigger import MovingUnloadTrigger, Observation
from large_release_measure import checked_json, ref


def replay(review_path):
    review = checked_json(ref(review_path))
    feedback = checked_json(review['actual'])
    detector = MovingUnloadTrigger(feedback['start'], review['face'])
    source = review['feedback']
    assert ref(source['path']) == source
    records = [json.loads(line) for line in Path(source['path']).open()]
    records.sort(key=lambda row: row['host_time'])
    expected = review['recorder_causal_scan']['clusters'][0]['first']
    event = None
    observed = 0
    for row in records:
        observed += 1
        event = detector.observe(Observation(
            row['axis'], row['feedback_count'], row['receive_time'],
            row['host_time'], row['position'],
            row['absolute_position_valid'], row['target_active']))
        if event is not None:
            break
    assert event == expected, (review_path, event, expected)
    assert all(v['latest_host_time'] <= event['host_time'] for v in event['axes'].values())
    projection = checked_json(review['projection'])
    assert event['host_time'] < projection['zero_origin']
    return dict(review=ref(review_path), feedback=source, matched_exactly=True,
                observed_packets=observed, first_event=event)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('reviews', nargs='+', type=Path)
    args = parser.parse_args()
    result = dict(cases=[replay(p) for p in args.reviews],
                  implementation=ref(Path(__file__).with_name('contact_release_trigger.py')),
                  script=ref(__file__), hardware_admission=False,
                  scope='First event matches independent recorder-causal scan exactly. '
                        'This is saved-history verification, not live deadline qualification.')
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print('Matched', len(result['cases']), 'independent first-event witnesses exactly.')


if __name__ == '__main__':
    main()
