"""Keep acquisition running beyond the unchanged five-second evaluation end."""
import math

RELEASE_SECONDS = 5.0
OUTPUT_ACQUISITION_PADDING = .020


def finish_window(origins, *, active_deadline, stop_deadline):
    values = list(origins)
    if not values or not all(math.isfinite(x) for x in
                             [*values, active_deadline, stop_deadline]):
        raise ValueError('Finite confirmed release origins and deadlines required')
    evaluation_end = max(values) + RELEASE_SECONDS
    finish = evaluation_end + OUTPUT_ACQUISITION_PADDING
    if finish > min(active_deadline, stop_deadline):
        raise ValueError('Full evaluation and acquisition padding do not fit original deadlines')
    return dict(evaluation_end=evaluation_end, finish_not_before=finish,
                measurement_seconds=RELEASE_SECONDS,
                acquisition_padding_seconds=OUTPUT_ACQUISITION_PADDING)
