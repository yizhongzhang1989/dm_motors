"""Narrow monitor allowance for the separately audited post-STOP reader."""


def validate_request(axis, row, source, emergency):
    if (emergency is None or axis not in (1,3) or not source
            or row['client_id'] != source or row['kind'] != 12
            or row['operation'] != 1 or row['duration'] != 2.1
            or row['addresses'] != [80] or row['valid_for'] != .05
            or type(row['request_id']) is not int or not 1<=row['request_id']<=20
            or any(row[k] for k in ('write','raw_values','token','owner','mode','data','value','task_id','operation_id'))):
        raise ValueError('Unbound or non-read-only post-STOP request')
    # This permits no motor operation or output. The independent reader must
    # separately prove actual FD+off feedback before each request and no renewal.
    return True
