"""Saved-data adapter retaining the original lifecycle checks and legacy scores."""
from saved_following_v9 import assess as previous_assess
from following_trajectory_v10 import evaluate


def assess(feedback, controller_states, **arguments):
    # Materialize once: callers may provide generators; all versions see the same rows.
    feedback, controller_states = list(feedback), list(controller_states)
    original = previous_assess(feedback, controller_states, **arguments)
    positions = {name: [[row['receive_time'], row['position']] for row in feedback
                        if row.get('axis') == axis]
                 for axis, name in ((1, 'A'), (2, 'B'))}
    result = evaluate(positions=positions, origins=original['controller_origins'],
                      begin=arguments['go']+arguments['begin'],
                      end=arguments['go']+arguments['end'],
                      direction=arguments['direction'],
                      requested_stroke_rad=arguments['requested_stroke_rad'],
                      reference_verified=True, protocol_verified=arguments['protocol_verified'],
                      lifecycle_verified=arguments['lifecycle_verified'],
                      free_verified=arguments['free_verified'])
    return dict(original, legacy_v9=original, score=result,
                scores=dict(original['scores'], v10=result),
                historical_qualification_credit=False)
