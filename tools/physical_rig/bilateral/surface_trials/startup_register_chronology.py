"""Join disabled startup reads to successful host-send intervals.

TX Frame.received_steady is recorded after transport.send() returns. A device
reply may already have been parsed by then. TxCompletion supplies the earlier
send boundary; it is a host-send witness, not a CAN ACK or device execution ACK.
This module does not interpret zero-command, STOP, or release timestamps.
"""

REGISTERS = (7, 9, 10, 21, 22, 23, 32, 80)
FLAGS = ('fd', 'brs', 'extended', 'rtr', 'error')


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _uint(value, name, positive=True):
    _require(type(value) is int and (value > 0 if positive else value >= 0),
             'Invalid integer ' + name)
    return value


def _frame(frame, completion=False):
    data = bytes(frame['data']) if completion else bytes.fromhex(frame['data'])
    _require(len(data) == frame['length'] == 8 and frame['channel'] == 0 and
             all(frame[k] is False for k in FLAGS), 'Invalid frame metadata')
    return (frame['can_id'] if completion else frame['id'], data,
            _uint(frame['received_steady'] if completion else frame['ns'], 'frame time'))


def capture_read_completion(message):
    """Keep the 24 startup-read witnesses, excluding periodic RID81 traffic."""
    f = message['frame']
    data = bytes(f['data'])
    return (f['can_id'] == 2047 and len(data) >= 4 and
            data[0] in (1, 2, 3) and data[1:3] == b'\x00\x33' and
            data[3] in REGISTERS)


def publisher_identity(node, subscriptions):
    """None until graph discovery is complete; callers retain their deadline.

    Each topic must have one writer belonging to the same can_bus participant.
    Counts alone can become visible before node-name metadata in Fast DDS.
    """
    result = {}
    participants = set()
    for sub in subscriptions:
        infos = node.get_publishers_info_by_topic(sub.topic_name)
        if len(infos) != 1:
            return None
        info = infos[0]
        if info.node_name != 'can_bus' or info.node_namespace != '/can/main':
            return None
        gid = bytes(info.endpoint_gid)
        if len(gid) < 16 or not any(gid[:12]):
            return None
        result[sub.topic_name] = gid.hex()
        participants.add(gid[:12])
    return result if result and len(participants) == 1 else None


def join_read(raw, completions, *, stage, axis, rid, epoch, token,
              client_name, matched_ns, now_ns):
    """Require one request, reply and successful completion in this startup.

    No tolerance for a reply before send-start. No invented witness for older
    recordings. Request/dispatch identities must be unique in the captured
    startup-read population; all frame fields and the observed TX stamp match.
    """
    _require(axis in (1, 2, 3) and rid in REGISTERS, 'Not a startup register')
    _uint(epoch, 'epoch'); _uint(matched_ns, 'startup boundary'); _uint(now_ns, 'now')
    _require(matched_ns < now_ns and isinstance(token, str) and bool(token) and
             client_name == f'/motor_{axis}/motor_controller', 'Invalid startup identity')
    request = bytes([axis, 0, 51, rid, 0, 0, 0, 0])
    prefix = request[:4]
    tx = [v for v in raw if v['stage'] == stage and v['kind'] == 'TX' and
          v['id'] == 2047 and v['data'] == request.hex() and v['ns'] > matched_ns]
    rx = [v for v in raw if v['stage'] == stage and v['kind'] == 'RX' and
          v['id'] == 0 and bytes.fromhex(v['data'])[:4] == prefix and v['ns'] > matched_ns]
    _require(len(tx) == len(rx) == 1, 'Missing or ambiguous startup request/reply')
    tx, rx = tx[0], rx[0]
    tx_id, tx_data, tx_ns = _frame(tx)
    _, reply, rx_ns = _frame(rx)
    candidates = [v for v in completions if v['stage'] == stage and
                  v['message']['frame']['can_id'] == tx_id and
                  bytes(v['message']['frame']['data']) == tx_data]
    _require(len(candidates) == 1, 'Missing or ambiguous send-completion witness')
    receipt = candidates[0]; c = receipt['message']
    _require(c['epoch'] == epoch and c['token'] == token and
             c['client_name'] == client_name and c['origin'] == 0 and
             c['active'] is False and type(c['priority']) is int and
             0 <= c['priority'] <= 3, 'Wrong completion identity or operation')
    dispatch = _uint(c['dispatch_id'], 'dispatch')
    sequence = _uint(c['request_sequence'], 'request sequence')
    population = [v['message'] for v in completions if
                  v['stage'] == stage and v['message']['epoch'] == epoch]
    _require(sum(v['dispatch_id'] == dispatch for v in population) == 1 and
             sum(v['token'] == token and v['request_sequence'] == sequence
                 for v in population) == 1, 'Reused dispatch/request identity')
    _require(_frame(c['frame'], completion=True) == (tx_id, tx_data, tx_ns),
             'Completion does not match observed TX')
    submitted = _uint(c['submitted_steady'], 'submitted')
    selected = _uint(c['selected_steady'], 'selected')
    expires = _uint(c['expires_steady'], 'expires')
    started = _uint(c['send_started_steady'], 'send start')
    completed = _uint(c['send_completed_steady'], 'send completion')
    received = _uint(receipt['at'], 'completion observer time')
    tx_at = _uint(tx['at'], 'TX observer time'); rx_at = _uint(rx['at'], 'RX observer time')
    _require(matched_ns < submitted <= selected <= started <= tx_ns <= completed <= received <= now_ns
             and selected < expires and tx_ns <= tx_at <= now_ns
             and started <= rx_ns <= rx_at <= now_ns,
             'Invalid send interval or reply before send-start')
    return dict(rid=rid, raw=int.from_bytes(reply[4:], 'little'), tx=tx_ns, rx=rx_ns,
                send_started=started, send_completed=completed, epoch=epoch,
                token=token, client_name=client_name, request_sequence=sequence,
                dispatch_id=dispatch, reply_during_send=rx_ns < completed,
                evidence='unique startup frame/reply plus genuine host-send completion')
