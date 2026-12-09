"""Exclusive prospective resource reservations; failed reservations are not refunded."""
from pathlib import Path
import json,sys,time
Q=Path(__file__).resolve().parent
sys.path.insert(0,str(Q/'adapters'))
from workflow_common import ref,read,put,checked
from operator_cancellation import require_running

from sequence_spec import load
SPEC=load(Q)
LIMITS=SPEC['resource_caps']
COSTS=dict(AC=dict(physical=1,AC=1,core=2,paired32=2),B=dict(physical=1,B=1,core=1,paired32=2),
           AB=dict(physical=1,AB=1,core=2,controller=1,paired32=2))
ROUTE_LIMITS=SPEC['route_caps']


def totals(events):
    result={k:0 for k in LIMITS};routes={k:0 for k in ROUTE_LIMITS}
    identities=set()
    for event in events:
        if event['trial'] in identities:raise ValueError('Duplicate reservation; no retry')
        identities.add(event['trial'])
        if event['kind'] not in COSTS or event['cost']!=COSTS[event['kind']]:raise ValueError('Changed reservation cost')
        for key,n in event['cost'].items():result[key]+=n
        if event['kind']=='B':routes[event['route']]+=1
    if any(result[k]>v for k,v in LIMITS.items()) or any(routes[k]>v for k,v in ROUTE_LIMITS.items()):
        raise ValueError('Original aggregate resource cap exceeded')
    return dict(resources=result,routes=routes)


def reserve(sequence_reference,kind,trial,route=None):
    sequence=read(sequence_reference);root=Path(sequence_reference['path']).parent
    if sequence['budget_owner']!=ref(__file__) or sequence['resource_caps']!=LIMITS or sequence['route_caps']!=ROUTE_LIMITS:
        raise ValueError('Exact prospective aggregate budget required')
    if (sequence.get('hardware_admission') is not True or sequence.get('software_fixture') is not False
            or (root/'CLOSED.json').exists() or (root/'SEQUENCE-FAILURE.json').exists()
            or time.monotonic()>=sequence['preparation_deadline'] or time.monotonic()+600>=sequence['phase_deadline']):
        raise ValueError('Sequence cannot reserve another operation')
    require_running(root)
    d=root/'resource-reservations';d.mkdir(exist_ok=True)
    events=[read(p) for p in sorted(d.glob('*.json'))]
    event=dict(sequence=sequence_reference,at=time.monotonic(),kind=kind,trial=trial,route=route,cost=COSTS[kind],
               automatic_retry=False,refundable=False)
    totals([*events,event])
    # Exclusive sequence owner serializes these reservations. No child can add an
    # operation: the pinned single-use reservation is checked again by its driver.
    return put(d/('%03d-%s.json'%(len(events)+1,trial)),event)


def validate(reservation,sequence_reference,kind,trial):
    e=read(reservation);sequence=read(sequence_reference);root=Path(sequence_reference['path']).parent
    if e['sequence']!=sequence_reference or e['kind']!=kind or e['trial']!=trial:
        raise ValueError('Reservation belongs to another operation')
    if sequence['resource_caps']!=LIMITS or sequence['route_caps']!=ROUTE_LIMITS:raise ValueError('Changed global caps')
    files=sorted((root/'resource-reservations').glob('*.json'))
    if not files or ref(files[-1])!=reservation:raise ValueError('Only latest exclusive reservation may execute')
    return totals([read(p)for p in files])
