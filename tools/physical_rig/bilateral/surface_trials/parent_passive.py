"""Use independent, loss-detecting passive CAN readers in a parent supervisor.

Existing frame/proof callbacks and finite deadlines are unchanged. Apply only
to an isolated source already transformed by source_priority.parent.
"""
from source_priority import replace_once


def install(source):
    begin = source.index("        wire_node = Node('contact_raw_parent_'")
    end = source.index('        operator = node.create_client(', begin)
    old = source[begin:end]
    if old.count('create_subscription(')!=1 or "for direction, topic in (('TX'," not in old:
        raise ValueError('Unexpected parent raw subscription block')
    setup = '''        import importlib.util
        from types import SimpleNamespace
        reader_path=Path('/home/robot/Documents/dm_motors/tools/physical_rig/bilateral/raw_observer/pipe_reader.py')
        require(hashlib.sha256(reader_path.read_bytes()).hexdigest()=='3d93e59948a62e82baa1d5f691d3d068dcc04611ddfab742ab66348235e7d128','Passive IPC reader changed')
        spec=importlib.util.spec_from_file_location('parent_passive_ipc',reader_path)
        reader=importlib.util.module_from_spec(spec);spec.loader.exec_module(reader)
        raw_rx=reader.RawRxPipe('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/raw-observer-build/build/raw_rx_observer','3c3426d420b13444de8c3b45556a1ac69d944d662a7c65240e0859bb5fc0572d')
        raw_tx=reader.RawRxPipe('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/surface19-raw-tx-build/build/raw_tx_observer','''
    # This binary is pinned by the existing independent passive-TX test receipt.
    from pathlib import Path
    import hashlib
    import json
    root = Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact')
    binary = root/'surface19-raw-tx-build/build/raw_tx_observer'
    digest = hashlib.sha256(binary.read_bytes()).hexdigest()
    receipt = json.loads((root/'surface19-tx-passive.json').read_text())
    if not receipt['completed'] or receipt['binary']!={'path':str(binary),'sha256':digest}:
        raise ValueError('Passive TX binary lacks its independent check')
    setup += repr(digest)+')\n'
    source = replace_once(source, old, setup)
    edits = [
        ('    wire_node = wire_executor = None',
         '    raw_rx = raw_tx = None\n    wire_node = wire_executor = None'),
        ('            if wire_executor is not None:\n                service_available(wire_executor, wire_count, time.monotonic, 12, .0006)',
         "            def interrupted(): return bool(strict and (signaled[0] is not None or terminal is not None))\n"
         "            if raw_rx is not None:raw_rx.drain(lambda row,now:raw('RX',SimpleNamespace(**row)),interrupted,96,.0008)\n"
         "            if raw_tx is not None:raw_tx.drain(lambda row,now:raw('TX',SimpleNamespace(**row)),interrupted,96,.0008)"),
        ("        wait(lambda: 'READY' in mon_events, monitor_launch_before+PARENT_READY)",
         "        wait(lambda: 'READY' in mon_events and raw_rx.sequence>0 and raw_tx.sequence>0 and\n"
         '             all(0<=time.monotonic()-p.latest<.020 for p in (raw_rx,raw_tx)),monitor_launch_before+PARENT_READY)'),
        ("        result['execution_complete'] = result['execution_complete'] and not result['cleanup_errors']",
         "        for name,pipe in (('raw_rx_ipc',raw_rx),('raw_tx_ipc',raw_tx)):\n"
         '            if pipe is not None:\n'
         '                try:\n'
         '                    result[name]=pipe.close()\n'
         "                    if result[name]['returncode']!=0:result['cleanup_errors'].append(name+' failed during close')\n"
         "                except Exception as error:result['cleanup_errors'].append(name+': '+repr(error))\n"
         "        result['execution_complete'] = result['execution_complete'] and not result['cleanup_errors']"),
    ]
    for old,new in edits:
        source = replace_once(source,old,new)
    return source
