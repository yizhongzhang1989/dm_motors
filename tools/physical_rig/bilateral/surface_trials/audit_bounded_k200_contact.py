"""Exact saved-command reconstruction for the selected bounded C protocol.

The independently joined raw capture and original signed .70Nm guard audit
remain required. This check verifies the extra .65Nm position projection and
the nominal schedule; it never supplies a physical or performance verdict.
"""
import bisect
import csv
import json
import math
from pathlib import Path
import subprocess
from build_unloaded_runtime import reference
from prepare_unloaded_profile import put
from unloaded_runtime_context import checked, read, COMPLETE_K200_BOUNDED_PROGRAM_SHA
import bounded_k200_contact26 as profile


def verify(plan_ref, commands_ref, summary_ref, bundle_ref, output, *, clearance):
    bundle=read(bundle_ref);summary=read(summary_ref)
    if (bundle['source_binary']['sha256'] != COMPLETE_K200_BOUNDED_PROGRAM_SHA
            or summary.get('bounded_k200_contact') is not True
            or summary['source_sha256'] != bundle['source_cpp']['sha256']):
        raise ValueError('Exact bounded return source identity required')
    checked(bundle['source_binary']);checked(bundle['replay'])
    checked(bundle['projection_header']);checked(bundle['schedule_header'])
    info=read(bundle['build_info'])
    if (info['source_sha256'] != summary['source_sha256']
            or info['bounded_return_header_sha256'] != summary['bounded_reference_header_sha256']
            or info['bounded_return_header_sha256'] != bundle['projection_header']['sha256']
            or info['bounded_return_plan_sha256'] != bundle['schedule_header']['sha256']):
        raise ValueError('Source/helper build identity differs')
    plan=list(csv.DictReader(checked(plan_ref).decode().splitlines()))
    fields=('position','velocity','kp','kd','torque')
    if len(plan)!=13001:raise ValueError('Complete500Hz26s plan required')
    anchor=int((float(plan[0]['position'])+12.5)*65535/25)
    for i,row in enumerate(plan):
        expected=profile.target_at(i,anchor,clearance)
        if (float(row['time'])!=i/500. or row['axis']!='3'
                or any(float(row[k])!=expected[k] for k in fields)):
            raise ValueError('Declared bounded profile differs')
    rows=[json.loads(line) for line in checked(commands_ref).decode().splitlines()]
    live=[r for r in rows if r['phase']!='neutral']
    if not live:raise ValueError('Missing source commands')
    times=[i/500. for i in range(13001)];inputs=[]
    for j,row in enumerate(live):
        if row['source']!=summary['source'] or row['phase'] not in ('probe','arming','plan'):
            raise ValueError('Source owner/phase differs')
        i=bisect.bisect_right(times,row['sample_elapsed'])-1
        if not 0<=i<13000:raise ValueError('Source sampled outside declared input')
        expected=plan[i]
        if (row['declared_position']!=float(expected['position'])
                or any(row[k]!=float(expected[k]) for k in fields[1:])):
            raise ValueError('Actual gain/declared reference differs from scheduled plan')
        age=row['reference_guard_age']
        if not (math.isfinite(age) and 0<=age<.006 and age<=row['guard_age']<.006):
            raise ValueError('Projection or actual feedback age outside original limit')
        inputs.append((j,row['declared_position'],row['guard_native_p'],row['guard_native_v'],age,row['kp']))
    output=Path(output);output.mkdir()
    with (output/'inputs.txt').open('x') as stream:
        for row in inputs:stream.write(' '.join(map(repr,row))+'\n')
    command=[bundle['replay']['path'],plan_ref['path'],str(output/'inputs.txt'),str(output/'replayed.csv')]
    run=subprocess.run(command,capture_output=True,text=True,timeout=20)
    put(output/'RUN.json',dict(command=command,returncode=run.returncode,stdout=run.stdout,stderr=run.stderr))
    if run.returncode:raise ValueError('Selected compiled projection rejected actual source history')
    actual=list(csv.DictReader((output/'replayed.csv').open()))
    if len(actual)!=len(live):raise ValueError('Incomplete actual source replay')
    for row,expected in zip(live,actual):
        if (row['position']!=float(expected['position']) or row['reference_guard_bound']!=float(expected['bound'])
                or type(row['reference_limited']) is not bool
                or row['reference_limited']!=(expected['limited']=='1')
                or float(expected['bound'])>.65
                or (row['phase']!='plan' and row['reference_limited'])):
            raise ValueError('Actual source projection differs from exact compiled replay')
    return put(output/'REVIEW.json',dict(passed=True,source=reference(__file__),plan=plan_ref,commands=commands_ref,
        summary=summary_ref,source_bundle=bundle_ref,rows=len(live),limited=sum(r['reference_limited'] for r in live),
        run=reference(output/'RUN.json'),replayed=reference(output/'replayed.csv'),
        maximum_bound=max(r['reference_guard_bound'] for r in live),physical_admission=False,
        scope='Exact scheduled source request/projection only; independent raw joins and signed guard still required'))
