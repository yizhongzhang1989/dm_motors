"""Prioritize the existing selected NEUTRAL reply reader in a copied monitor.

No additional DDS reader, motor command, proof exception or deadline extension.
The existing BE reader keeps its QoS, filter and first-identical deduplication.
Only its dispatch changes; observations still enter the original C26 proof at
the monitor's actual callback time. RMW timestamps are diagnostics. Humble's
one-argument callback API is preserved. The dedicated reader takes samples
directly, in the same single thread, to avoid per-sample executor wait-set work.
"""
from source_priority import replace_once


def monitor(source):
    source = replace_once(source,
        '    monitor = Monitor(c, time.monotonic())',
        '''    class CriticalReplyReader:
        def __init__(self):
            self.subscription=None
            self.last_message_info=None
        def spin_once(self, timeout_sec):
            sub=self.subscription
            self.last_message_info=None
            with sub.handle:
                msg_info=sub.handle.take_message(sub.msg_type,sub.raw)
            if msg_info is not None:
                self.last_message_info=msg_info[1]
                sub.callback(msg_info[0])
    critical_count=[0]
    critical_node=Node('contact_monitor_ack_'+uuid.uuid4().hex[:8],context=node.context,start_parameter_services=False,enable_rosout=False)
    critical_executor=CriticalReplyReader()
    critical_delivery=dict(callbacks=0, selected_callbacks=0, first=None)
    monitor = Monitor(c, time.monotonic())''')
    old = '''        def neutral_best_effort(message):
            if (message.client_id==monitor.c['c_source'] and message.kind==2 and
                    message.request_id==FirstNeutralReply.REQUEST_ID):
                monitor.first_neutral_reply.best_effort_seen=time.monotonic()
                critical_reply(message)
            else:
                source_count[0] += 1  # Account for this drained callback too.
        callbacks.append(source_node.create_subscription(MotorReply, '/motor_3/control_result',
            neutral_best_effort, QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT,
                                           durability=DurabilityPolicy.VOLATILE)))'''
    new = '''        def neutral_best_effort(message):
            critical_count[0] += 1
            critical_delivery['callbacks'] += 1
            if (message.client_id==monitor.c['c_source'] and message.kind==2 and
                    message.request_id==FirstNeutralReply.REQUEST_ID):
                observed=time.monotonic()
                critical_delivery['selected_callbacks'] += 1
                if critical_delivery['first'] is None:
                    message_info=critical_executor.last_message_info or {}
                    before=time.monotonic()
                    ros_now=node.get_clock().now().nanoseconds
                    after=time.monotonic()
                    critical_delivery['first']=dict(callback_time=observed,
                        source_timestamp_ns=int(message_info.get('source_timestamp',0)),
                        received_timestamp_ns=int(message_info.get('received_timestamp',0)),
                        clock_before=before,clock_ros_ns=ros_now,clock_after=after,
                        scope='RMW timestamps are diagnostic only; actual callback time governs proof')
                monitor.first_neutral_reply.best_effort_seen=observed
                critical_reply(message)
        callbacks.append(critical_node.create_subscription(MotorReply, '/motor_3/control_result',
            neutral_best_effort, QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT,
                                           durability=DurabilityPolicy.VOLATILE)))
        critical_executor.subscription=callbacks[-1]'''
    source = replace_once(source, old, new)
    source = replace_once(source,
        '                if not stop_batch(): bounded_callbacks(source_executor,source_count,time.monotonic,8,.00035,stop_batch)',
        '                if not stop_batch(): bounded_callbacks(critical_executor,critical_count,time.monotonic,32,.00035,stop_batch)\n'
        '                if not stop_batch(): bounded_callbacks(source_executor,source_count,time.monotonic,8,.00035,stop_batch)')
    source = replace_once(source,
        '            startup_cap_be=cap_be.report())',
        '            startup_cap_be=cap_be.report(), critical_ack_delivery=critical_delivery)')
    source = replace_once(source,
        '        source_executor.remove_node(source_node)',
        '        critical_node.destroy_node()\n'
        '        source_executor.remove_node(source_node)')
    return source
