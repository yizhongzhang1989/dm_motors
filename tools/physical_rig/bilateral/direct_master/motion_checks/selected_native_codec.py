

def decode_mit(data, identity):
    if len(data) != 8 or any(type(x) is not int or not 0 <= x <= 255 for x in data):
        raise ValueError('Malformed MIT bytes')
    if data[:7] == [255] * 7 and data[7] in (0xfc, 0xfd, 0xfe):
        return None
    raw = ((data[0] << 8) | data[1], (data[2] << 4) | (data[3] >> 4),
           ((data[3] & 15) << 8) | data[4], (data[5] << 4) | (data[6] >> 4),
           ((data[6] & 15) << 8) | data[7])
    return (raw[0] * 2 * identity['pmax'] / 65535 - identity['pmax'],
            raw[1] * 2 * identity['vmax'] / 4095 - identity['vmax'],
            raw[2] * 500 / 4095, raw[3] * 5 / 4095,
            raw[4] * 2 * identity['tmax'] / 4095 - identity['tmax'])

def native_estimate(actual, feedback, identity):
    # MIT P uses compact device p_m, not the software-unwrapped joint position.
    q = feedback['native_position']
    v = identity['direction'] * feedback['velocity']
    return actual[2] * (actual[0] - q) + actual[3] * (actual[1] - v) + actual[4]

def latest_at_or_before(history, stamp):
    return next(((t, actual) for t, actual in reversed(history) if t <= stamp), (None, None))
