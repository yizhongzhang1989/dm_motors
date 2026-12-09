"""Give existing C request/reply witnesses a bounded, separate ROS executor.

Transform isolated archived supervisors only. No new subscriptions, commands,
proof exceptions, or deadline changes. The same callbacks validate every row.
"""


def replace_once(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'Unexpected supervisor source at {old!r}')
    return source.replace(old,new)


def monitor(source):
    edits = [
        ('    monitor = Monitor(c, time.monotonic())',
         "    source_count=[0]\n"
         "    source_node=Node('contact_monitor_source_'+uuid.uuid4().hex[:8],context=node.context,start_parameter_services=False,enable_rosout=False)\n"
         "    source_executor=SingleThreadedExecutor(context=node.context)\n"
         "    source_executor.add_node(source_node)\n"
         '    monitor = Monitor(c, time.monotonic())'),
        ('        counter = c_feedback_count if',
         '        counter = source_count if prefix==(3,) and method in (monitor.control_request,monitor.control_reply) else c_feedback_count if'),
        ("callbacks.append(node.create_subscription(MotorRequest, f'/motor_{a}/control',",
         "callbacks.append((source_node if a==3 else node).create_subscription(MotorRequest, f'/motor_{a}/control',"),
        ("callbacks.append(node.create_subscription(MotorReply, f'/motor_{a}/control_result',",
         "callbacks.append((source_node if a==3 else node).create_subscription(MotorReply, f'/motor_{a}/control_result',"),
        ('                if raw_rx is not None:raw_rx.drain(',
         '                if not stop_batch(): bounded_callbacks(source_executor,source_count,time.monotonic,8,.00035,stop_batch)\n'
         '                if raw_rx is not None:raw_rx.drain('),
        ('        c_feedback_executor.remove_node(c_feedback_node)',
         '        source_executor.remove_node(source_node)\n'
         '        source_executor.shutdown(timeout_sec=0.)\n'
         '        source_node.destroy_node()\n'
         '        c_feedback_executor.remove_node(c_feedback_node)'),
    ]
    for old,new in edits:
        source = replace_once(source,old,new)
    return source


def parent(source):
    edits = [
        ('    main_count, wire_count = [0], [0]',
         '    main_count, wire_count, source_count = [0], [0], [0]\n'
         '    source_node = source_executor = None'),
        ('        if method != "native": main_count[0] += 1',
         '        if method in ("control_request","reply"): source_count[0] += 1\n'
         '        elif method != "native": main_count[0] += 1'),
        ("            phase('main_spin')",
         "            phase('main_spin')\n"
         '            if source_executor is not None:\n'
         '                service_available(source_executor,source_count,time.monotonic,8,.00035)'),
        ("        callbacks.append(node.create_subscription(MotorRequest, '/motor_3/control',",
         "        source_node = Node('contact_parent_source_'+str(os.getpid()),context=node.context,start_parameter_services=False)\n"
         '        source_executor = SingleThreadedExecutor(context=node.context)\n'
         '        source_executor.add_node(source_node)\n'
         "        callbacks.append(source_node.create_subscription(MotorRequest, '/motor_3/control',"),
        ("        callbacks.append(node.create_subscription(MotorReply, '/motor_3/control_result',",
         "        callbacks.append(source_node.create_subscription(MotorReply, '/motor_3/control_result',"),
        ('            main_executor.remove_node(node)',
         '            if source_executor is not None:\n'
         '                source_executor.remove_node(source_node)\n'
         "                require(source_executor.shutdown(timeout_sec=0.), 'Source executor still executing at teardown')\n"
         '                source_node.destroy_node()\n'
         '            main_executor.remove_node(node)'),
    ]
    for old,new in edits:
        source = replace_once(source,old,new)
    return source
