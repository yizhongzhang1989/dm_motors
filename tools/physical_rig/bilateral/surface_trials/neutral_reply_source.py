"""Add a filtered BE reader alongside the existing reliable C reply reader.

Install only into an isolated monitor that already has the source executor.
Both readers invoke the original callback. The first-delivery helper rejects
conflicts and prevents a late identical duplicate overwriting its receipt time.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    helper = Path(__file__).with_name('first_neutral_reply.py').read_text()
    source = replace_once(source, 'def diagnostic_value(value):',
                          helper + '\n\ndef diagnostic_value(value):')
    source = replace_once(source, '        self.active_event_emitted = False',
                          "        self.first_neutral_reply = FirstNeutralReply(self.c['c_source'])\n"
                          '        self.active_event_emitted = False')
    marker = "        self.observe_control_callback('reply', axis, row, now)"
    source = replace_once(source, marker, marker + '\n'
                          '        if axis==3 and not self.first_neutral_reply.accept(row,now):\n'
                          '            return')
    marker = '        for axis in (1, 2):\n            converted = receive(cap_be.observe, REPLY_FIELDS, axis)'
    source = replace_once(source, marker, '''        critical_reply = receive(monitor.control_reply, REPLY_FIELDS, 3)
        def neutral_best_effort(message):
            if (message.client_id==monitor.c['c_source'] and message.kind==2 and
                    message.request_id==FirstNeutralReply.REQUEST_ID):
                monitor.first_neutral_reply.best_effort_seen=time.monotonic()
                critical_reply(message)
            else:
                source_count[0] += 1  # Account for this drained callback too.
        callbacks.append(source_node.create_subscription(MotorReply, '/motor_3/control_result',
            neutral_best_effort, QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT,
                                           durability=DurabilityPolicy.VOLATILE)))
''' + marker)
    source = replace_once(source, 'return dict(final_sample_chronology=self.final_samples.report(),',
                          'return dict(first_neutral_reply=self.first_neutral_reply.report(),'
                          'final_sample_chronology=self.final_samples.report(),')
    return source
