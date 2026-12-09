"""Derive a read-only A/C recorder from the frozen two-source recorder."""
import ast
import hashlib
from pathlib import Path


PARENT_SHA='f81e346128cf30b379b1350f85f564a13d45e679bb567c9218f898ad081f05db'


def prepare_recorder(parent,dest):
    parent,dest=Path(parent),Path(dest)
    source=parent.read_text()
    if hashlib.sha256(parent.read_bytes()).hexdigest()!=PARENT_SHA:
        raise ValueError('Frozen recorder parent changed')
    tree=ast.parse(source);lines=source.splitlines(True)
    definitions={n.name:n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef))}
    node=definitions['controller_bindings']
    lines[node.lineno-1:node.end_lineno]=['''def controller_bindings(namespace, source):
    if namespace != '/bilateral_control' or source != LEGACY_SOURCE:
        raise ValueError('Only the unchanged legacy IDLE witness is recorded')
    return [dict(topic='/bilateral_control/state', source=LEGACY_SOURCE, role='original')]
''']
    source=''.join(lines)
    changes={
        "return [dict(source=ab_source, axes=[1, 2]), dict(source=c_source, axes=[3])]":
            "return [dict(source=ab_source, axes=[1]), dict(source=c_source, axes=[3])]",
        "suffix = 'setpoint' if axis in (1, 2) else 'target'":"suffix = 'target'",
        'targets = JointTargetReadiness(target_bindings(args.controller_source, args.c_target_source))':
            'targets = JointTargetReadiness(target_bindings(args.target_source, args.c_target_source))',
        "choices=(2,), default=[2]":"choices=(2,), default=None",
        'if args.target_source != args.controller_source or args.target_axes != [1, 2] or args.output_observation_axes != [2]:':
            'if args.target_axes != [1] or args.output_observation_axes:',
        "parser.error('Ordinary recording requires exact research-source AB targets, a distinct C source, and B output81')":
            "parser.error('Independent recording requires A-only targets, separate C targets, and no B output81')",
        '"""Read-only ordinary AB/C26 recorder with two controller and two target sources.':
            '"""Read-only independent A/C recorder with legacy IDLE and two target sources.',
        "names = ['feedback', 'state', 'bilateral', 'targets', 'wire', 'bus', 'observations', 'control', 'replies']":
            "names = ['feedback', 'state', 'bilateral', 'targets', 'wire', 'bus', 'observations', 'control', 'replies', 'optional_submissions']",
        'from can_bus.msg import Frame, Status': 'from can_bus.msg import Frame, Status, TxFrame',
        "    for kind, topic in (('RX', '/can/main/rx'), ('TX', '/can/main/tx_observed')):":
            """    # Preserve the driver's submission clock separately from broker TX.
    # Read-only subscription; optional native requests only, no target traffic.
    subscriptions.append(node.create_subscription(TxFrame, '/can/main/tx',
        lambda msg: record('optional_submissions', msg, topic='/can/main/tx')
        if msg.priority == 3 else None, reliable))
    for kind, topic in (('RX', '/can/main/rx'), ('TX', '/can/main/tx_observed')):""",
    }
    for old,new in changes.items():
        if source.count(old)!=1:raise ValueError('Recorder preparation mismatch: '+old)
        source=source.replace(old,new)
    source=add_motor_submission_capture(source)
    ast.parse(source)
    with dest.open('x')as f:f.write(source)


def add_motor_submission_capture(source):
    old="'control', 'replies', 'optional_submissions']"
    assert source.count(old)==1
    source=source.replace(old,"'control', 'replies', 'optional_submissions', 'motor_submissions']")
    old="""    # Preserve the driver's submission clock separately from broker TX.
    # Read-only subscription; optional native requests only, no target traffic.
    subscriptions.append(node.create_subscription(TxFrame, '/can/main/tx',
        lambda msg: record('optional_submissions', msg, topic='/can/main/tx')
        if msg.priority == 3 else None, reliable))"""
    new="""    # Keep submission identity/TTL and observed TX as separate evidence.
    # Reuse this endpoint; do not record the 0x7ff compact polling stream.
    def submission(message):
        channel = submission_channel(message.priority, message.frame.can_id)
        if channel is not None:
            record(channel, message, topic='/can/main/tx')

    subscriptions.append(node.create_subscription(TxFrame, '/can/main/tx',
        submission, reliable))"""
    assert source.count(old)==1;source=source.replace(old,new)
    marker="\n\ndef recording_duration(protocol):"
    addition='''

def submission_channel(priority, can_id):
    """Capture optional reads and owned motor routes, including malformed payloads.

    Payload/ownership validation belongs to the auditor. Keeping suspect motor
    frames is essential: a capture filter must not hide a protocol violation.
    """
    if priority == 3:
        return 'optional_submissions'
    if priority in (0, 1) and can_id in (
            1, 2, 3, 0x101, 0x102, 0x103, 0x201, 0x202, 0x203, 0x301, 0x302, 0x303):
        return 'motor_submissions'
    return None
'''
    assert source.count(marker)==1;source=source.replace(marker,addition+marker)
    compile(source,'ac_independent_recorder.py','exec')
    return source
