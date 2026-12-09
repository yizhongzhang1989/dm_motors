"""Validate a cancelled B output read as a notification, never a measurement."""
import math


def cancelled_after_stop(row, source, identity, epoch, fence, observed, previous=None):
    if row['state'] != 3 or row['valid'] is not False:
        return False

    def require(ok, message):
        if not ok:
            raise ValueError(message)

    require(fence is not None and math.isfinite(fence) and observed >= fence,
            'Output cancellation before stop')
    require(row['motor_id'] == 2 and row['register_address'] == 81
            and row['sensor'] == 'output_encoder' and row['source_id'] == source
            and row['bus_epoch'] == epoch and row['profile'] == 'j4310_v12'
            and row['task_id'] == 0 and not row['session_locked']
            and not row['device_sample_time_known'], 'Output cancellation identity')
    require(row['direction'] == identity['direction']
            and row['software_offset'] == identity['software_offset']
            and all(row[name] == identity[key] for name, key in
                    (('mapping_p', 'pmax'), ('mapping_v', 'vmax'), ('mapping_t', 'tmax'))),
            'Output cancellation mapping')
    require(any(row['message'].startswith(reason) for reason in
                ('neutral output retired position observation', 'STOP retired native observation')),
            'Unexpected output retirement reason')
    requested, tx, rx, completed = (row[k] for k in
                                   ('requested_steady', 'tx_steady', 'rx_steady', 'completed_steady'))
    require(all(type(v) is int and v >= 0 for v in (requested, tx, rx, completed))
            and 0 < requested <= completed
            and (tx == 0 or requested <= tx <= completed)
            and (rx == 0 or 0 < tx <= rx <= completed)
            and fence <= completed * 1e-9
            and 0 <= observed - completed * 1e-9 < .020,
            'Output cancellation chronology')
    require(type(row['observation_id']) is int and row['observation_id'] > 0
            and type(row['observation_epoch']) is int and row['observation_epoch'] > 0,
            'Output cancellation sequence')
    if previous is not None:
        require(row['observation_id'] > previous['observation_id']
                and row['observation_epoch'] == previous['observation_epoch'],
                'Output cancellation replay or epoch change')
    return True
