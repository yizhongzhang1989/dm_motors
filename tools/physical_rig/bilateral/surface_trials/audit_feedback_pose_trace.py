"""Exact source state/request replay. Physical wire and restored-pose checks remain separate."""
from pathlib import Path
import csv
import hashlib
import json
import math
import subprocess


def reference(path):
    p=Path(path).resolve()
    return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def checked(value):
    if reference(value['path'])!=value:raise ValueError('Pose replay dependency changed')
    return Path(value['path'])


def require(value,message):
    if not value:raise ValueError(message)


def verify(*,trace,commands,summary,bundle,output):
    trace,commands,summary,output=map(Path,(trace,commands,summary,output))
    require(not output.exists(),'New audit output required')
    for item in bundle.values():
        if isinstance(item,dict) and set(item)=={'path','sha256'}:checked(item)
    source=json.loads(summary.read_text())
    require(source['success'] is True and source['reason']=='pose_preparation_complete','Successful source completion required')
    require(source['feedback_pose_preparation'] is True and source['pose_phase']==2,'Completed selected pose state required')
    require(source['release_protocol']=='feedback_pose_prepare7_v1' and source['planned_duration']==7.,'Exact pose protocol required')
    require(source['source_sha256']==bundle['source_cpp']['sha256'] and
            source['feedback_pose_header_sha256']==bundle['control_header']['sha256'] and
            source['feedback_pose_raw_header_sha256']==bundle['raw_header']['sha256'], 'Actual source identity mismatch')
    lines=trace.read_text().splitlines();kinds=[line.split()[0]for line in lines]
    require(kinds.count('GO')==kinds.count('WITHDRAW')==1,'One original GO and successful withdrawal required')
    go=lines[kinds.index('GO')].split()
    require(len(go)==6 and [float(go[i])for i in (1,3,4)]==[source['started'],source['pose_original_a'],source['pose_original_c']], 'Trace origins differ from actual source')
    output.mkdir()
    command=[str(checked(bundle['replay'])),str(trace),str(output/'replayed.csv')]
    result=subprocess.run(command,capture_output=True,text=True,timeout=20)
    (output/'RUN.json').write_text(json.dumps(dict(command=command,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr),indent=2)+'\n')
    require(result.returncode==0,'Original pose event replay rejected: '+result.stderr)
    replay_summary=json.loads(result.stdout)
    require(replay_summary['complete'] is True,'Incomplete original replay')
    replay=list(csv.DictReader((output/'replayed.csv').open()))
    published=[r for r in replay if kinds[int(r['event'])-1]=='PUBLISH']
    rows=[json.loads(line)for line in commands.read_text().splitlines()]
    actual=[r for r in rows if r['phase']=='plan']
    require(len(actual)==len(published)==replay_summary['published'] and bool(actual),'Actual published request count mismatch')
    maximum=0.;limited=0
    for revision,(expected,observed) in enumerate(zip(published,actual),1):
        require(observed['feedback_pose_preparation'] is True and observed['axis']==3 and
                observed['source']==source['source'] and observed['mode']==1,'Unexpected source/axis/mode')
        require(observed['velocity']==observed['torque']==0.,'Unexpected velocity or feedforward request')
        require(all(float(expected[k])==observed[k]for k in ('position','kp','kd')),'Actual request differs from state replay')
        require(observed['pose_revision']==revision and observed['pose_phase']==int(expected['phase']),'Actual state revision differs')
        require(float(expected['time'])<=observed['monotonic_before']<=observed['monotonic_after'],'Request causal time reversed')
        require(0<=observed['guard_age']<.006 and 0<=observed['guard_bound']<=.7,'Actual independent guard failed')
        require(observed['reference_guard_bound']==float(expected['bound'])<=.65,'Working guard replay differs')
        require(observed['reference_limited']==bool(int(expected['limited'])),'Projection decision differs')
        maximum=max(maximum,float(expected['bound']));limited+=int(expected['limited'])
    withdrawal=[r for r in rows if r['phase']=='neutral']
    require(len(withdrawal)==1 and rows[-1]==withdrawal[0],'One final source withdrawal required')
    neutral=withdrawal[0];trigger=source['release_trigger']
    require(neutral['message_type']=='MotorRequest' and neutral['operation']==10 and neutral['axis']==3,'Actual source NEUTRAL required')
    require(trigger<=neutral['monotonic_before']<=neutral['monotonic_after']<=trigger+.004,'Source withdrawal exceeded original4ms limit')
    require(source['started']<trigger<=source['started']+7. and source['axes']['3']['neutral_dds_acked'],'Bounded release or DDS acknowledgement missing')
    require(source['pose_A_feedback_count']==kinds.count('A') and source['pose_C_feedback_count']==kinds.count('C'),'Feedback event count differs')
    require(all(math.isfinite(float(r['position']))for r in published),'Nonfinite published reference')
    review=dict(passed=True,trace=reference(trace),commands=reference(commands),summary=reference(summary),
        bundle=bundle,source=reference(__file__),replay_run=reference(output/'RUN.json'),
        actual_published_requests=len(actual),feedback_events=dict(A=kinds.count('A'),C=kinds.count('C')),
        maximum_working_bound_Nm=maximum,limited_requests=limited,
        source_withdrawal_latency_ms=(neutral['monotonic_after']-trigger)*1000,
        deterministic_state_and_request_match=True,
        independent_physical_wire_verified=False,restored_pose_verified=False,
        physical_preparation_qualified=False,performance_credit=0,hardware_admission=False)
    path=output/'REVIEW.json';path.write_text(json.dumps(review,indent=2)+'\n')
    return review
