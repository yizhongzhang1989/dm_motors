"""Reuse the two finite source message objects between completed publishes."""


class PairedMessages:
    def __init__(self, source, setpoint_type, target_type):
        self.pair = tuple((axis, setpoint_type(client_id=source, valid_for=.03,
                         target=target_type(mode=1))) for axis in (1, 3))

    def prepare(self, point, sequence, stamp):
        for axis, message in self.pair:
            parameters = point.parameters(axis)
            message.request_id = sequence
            message.sequence = sequence
            message.header.stamp = stamp
            message.target.velocity = parameters['velocity']
            message.target.kd = parameters['kd']
            message.target.torque = parameters['torque']
        return self.pair
