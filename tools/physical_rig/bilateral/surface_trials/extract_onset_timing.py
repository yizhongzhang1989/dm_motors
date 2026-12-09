"""Freeze measured source decisions and every selected host send for simulation."""
import json
from pathlib import Path
import sys
from audit_ac_onset import read, ref


def extract(folder, review):
    p=Path(folder);r=p/'runtime';checked=read(review)
    assert checked['integrity_passed'] and checked['parent']==ref(p/'RESULT.json')
    assert checked['source_records']==ref(r/'source-RECORDS.json')
    assert checked['independent_recording']['records']==ref(r/'recorder-RECORDS.json')
    source=read(r/'source-RECORDS.json');capture=read(r/'recorder-RECORDS.json')
    outcome=read(r/'source-RESULT.json');assert outcome['passed']
    start=outcome['source_start'];grid=31250
    ceil=lambda ns:(ns+grid-1)//grid
    rows=[v for v in source['published'] if v['axis']==3]
    assert [v['value']['sequence'] for v in rows]==list(range(1,len(rows)+1))
    decisions=[[ceil(v['at']-v['due']),ceil(v['at']-v['feedback_ns'])] for v in rows]
    sends=[]
    for row in capture['completed']:
        v=row['value'];cx=v['context']
        if not cx['present']:continue
        sends.append([ceil(v['send_completed_steady']-start),v['frame']['can_id'],cx['source_sequence']-1,ceil(v['send_completed_steady']-cx['feedback_received_steady'])])
    assert len(sends)==checked['selected_commands'] and sends
    return dict(schema=1,grid_ns=grid,decisions=decisions,sends=sends,
                provenance=dict(review=ref(review),source=ref(r/'source-RECORDS.json'),recorder=ref(r/'recorder-RECORDS.json')),
                semantics='Repeat the measured finite scheduling pattern at N*2ms. Preserve repeats and skipped selections; generate new policy commands from coupled simulated feedback. Ceil host offsets/ages to grid, then select latest simulated feedback no newer than the aged cutoff. Configured command/feedback transit is additional physical transit, not included in host send ages. Finite stress coverage only; no hardware calibration or all-jitter guarantee.')


if __name__=='__main__':
    folder,review,output=sys.argv[1:]
    with Path(output).open('x') as stream:json.dump(extract(folder,review),stream,indent=2)
