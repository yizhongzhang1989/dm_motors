"""Exact compiled reconstruction of the fixed C hold reference; read-only scoring."""
import bisect,csv,json,math,subprocess
from pathlib import Path
from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from unloaded_runtime_context import read,checked,COMPLETE_FIXED_HOLD_PROGRAM_SHA
import bounded_contact_fixed_hold26 as profile


def verify(plan_ref,commands_ref,summary_ref,bundle_ref,output,*,clearance):
    bundle=read(bundle_ref);summary=read(summary_ref)
    if (bundle['source_binary']['sha256']!=COMPLETE_FIXED_HOLD_PROGRAM_SHA
            or summary.get('fixed_contact_hold') is not True
            or summary.get('bounded_k200_contact') is not True
            or summary['source_sha256']!=bundle['source_cpp']['sha256']):
        raise ValueError('Exact fixed hold source identity required')
    for key in ('source_binary','replay','projection_header','base_projection_header','schedule_header','profile'):
        checked(bundle[key])
    info=read(bundle['build_info'])
    if (info['source_sha256']!=summary['source_sha256']
            or info['bounded_return_header_sha256']!=summary['bounded_reference_header_sha256']
            or info['bounded_return_header_sha256']!=bundle['projection_header']['sha256']
            or info['bounded_return_plan_sha256']!=bundle['schedule_header']['sha256']
            or bundle['profile']['sha256']!=ref(Path(profile.__file__))['sha256']):
        raise ValueError('Fixed hold source/helper build identity differs')
    plan=list(csv.DictReader(checked(plan_ref).decode().splitlines()))
    fields=('position','velocity','kp','kd','torque')
    if len(plan)!=13001:raise ValueError('Complete500Hz26s plan required')
    anchor=int((float(plan[0]['position'])+12.5)*65535/25)
    for i,row in enumerate(plan):
        expected=profile.target_at(i,anchor,clearance)
        if (float(row['time'])!=i/500. or row['axis']!='3'
                or any(float(row[k])!=expected[k]for k in fields)):
            raise ValueError('Declared fixed hold nominal profile differs')
    rows=[json.loads(line)for line in checked(commands_ref).decode().splitlines()]
    live=[row for row in rows if row['phase']!='neutral']
    if not live:raise ValueError('Missing source commands')
    clock=[i/500. for i in range(13001)];inputs=[]
    for j,row in enumerate(live):
        if (row['source']!=summary['source']or row['phase']not in ('probe','arming','plan')
                or row.get('fixed_contact_hold')is not True):
            raise ValueError('Fixed hold source owner/phase differs')
        i=bisect.bisect_right(clock,row['sample_elapsed'])-1
        if not 0<=i<13000:raise ValueError('Source sampled outside declared input')
        expected=plan[i]
        if (row['declared_position']!=float(expected['position'])
                or any(row[k]!=float(expected[k])for k in fields[1:])):
            raise ValueError('Actual gain/declared reference differs from scheduled plan')
        age=row['reference_guard_age']
        if not(math.isfinite(age)and 0<=age<.006 and age<=row['guard_age']<.006):
            raise ValueError('Projection or actual feedback age outside original limit')
        inputs.append((j,row['sample_elapsed'],int(row['phase']=='plan'),row['declared_position'],
            row['guard_native_p'],row['guard_native_v'],age,row['kp']))
    output=Path(output);output.mkdir()
    with (output/'inputs.txt').open('x')as f:
        for row in inputs:f.write(' '.join(map(repr,row))+'\n')
    command=[bundle['replay']['path'],plan_ref['path'],str(output/'inputs.txt'),str(output/'replayed.csv')]
    cp=subprocess.run(command,capture_output=True,text=True,timeout=20)
    run=put(output/'RUN.json',dict(command=command,returncode=cp.returncode,stdout=cp.stdout,stderr=cp.stderr))
    if cp.returncode:raise ValueError('Compiled fixed hold replay rejected source history')
    actual=list(csv.DictReader((output/'replayed.csv').open()))
    if len(actual)!=len(live):raise ValueError('Incomplete fixed hold replay')
    for row,wanted in zip(live,actual):
        for key,column in [('position','position'),('reference_guard_bound','bound'),
            ('held_requested_reference','held_requested_reference'),('hold_reference_position','hold_reference_position'),
            ('hold_reference_elapsed','hold_reference_elapsed')]:
            if row[key]!=float(wanted[column]):raise ValueError('Actual fixed hold value differs: '+key)
        for key,column in [('reference_limited','limited'),('hold_reference_active','hold_reference_active'),
            ('hold_reference_latched','hold_reference_latched')]:
            if type(row[key])is not bool or row[key]!=(wanted[column]=='1'):
                raise ValueError('Actual fixed hold state differs: '+key)
        if float(wanted['bound'])>.65 or(row['phase']!='plan'and(row['reference_limited']or row['hold_reference_latched'])):
            raise ValueError('Fixed hold violated working/probe boundary')
    end=json.loads(cp.stdout)
    for key,value in [('hold_reference_latched',end['latched']),('hold_reference_position',end['latch_position']),
                      ('hold_reference_elapsed',end['latch_elapsed'])]:
        if summary[key]!=value:raise ValueError('Fixed hold final state differs: '+key)
    return put(output/'REVIEW.json',dict(passed=True,source=ref(Path(__file__)),plan=plan_ref,
        commands=commands_ref,summary=summary_ref,source_bundle=bundle_ref,rows=len(live),
        limited=sum(x['reference_limited']for x in live),run=run,replayed=ref(output/'replayed.csv'),
        maximum_bound=max(x['reference_guard_bound']for x in live),latch_elapsed=end['latch_elapsed'],
        latch_position=end['latch_position'],physical_admission=False,
        scope='Exact original nominal schedule, published reference state and projection only; raw joins, original guards and all actual performance gates remain independently required.'))
