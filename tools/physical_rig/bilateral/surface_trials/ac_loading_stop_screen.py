"""Complete the three untested timing corners of the selected offline return."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import sys

from ac_loading_raw_review import review
from trace_archive import archive_trace


def run(parent, output):
    N=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
    sys.path.insert(0,str(N))
    import root_session96_C_event_enabled_support as z
    m=z.m;parent=Path(parent).resolve();output=Path(output).resolve()
    geometry=m.read(parent/'RESULT.json')
    assert geometry['completed'] and not geometry['hardware_admission'] and len(geometry['rows'])==24
    original=m.read(geometry['parent']['path'],geometry['parent']['sha256'])
    closure=m.read(original['closure']['path'],original['closure']['sha256'])
    assert m.ref(original['binary']['path'])==original['binary']
    assert all(m.sha(p)==h for p,h in closure['dependencies'].items())
    selection=m.read(original['selection']['path'],original['selection']['sha256'])
    plan=selection['plans']['P328-D128'];assert m.ref(plan['path'])==plan
    output.mkdir();m.write(output/'BEFORE.json',z.fresh())
    m.write(output/'INTENT.json',dict(parent=m.ref(parent/'RESULT.json'),binary=original['binary'],
        plan=plan,source=m.ref(__file__),new_cases=72,nominal_reused=24,
        corners=['latezero','latefd','lateboth'],reuse_corrected_first_case=True,hardware_admission=False,
        scope='Same finite physical/code/stop limits; no early guard-triggered coast simulation, no hardware action.'))
    rows=[]
    for saved in geometry['rows']:
        assert saved['guards_passed'] and saved['profile']==[328,128]
        old=Path(saved['run']['path']).parent
        row=copy.deepcopy(saved);row.update(timing='0',reused=m.ref(old/'RESULT.json'));rows.append(row)
        for timing in ('latezero','latefd','lateboth'):
            previous=N/'resume-20261118-contact/session99-ac-loading-stop001'/(old.name+'--'+timing)
            if old.name=='P328-D128-J1-original' and timing=='latezero':
                correction=m.read(previous/'REVIEW-CORRECTION001.json',
                    '8f9858d8d22bb8bc1ad010bec4317f9c727651d66808fd22485e89707f3bc033')
                assert correction['passed'] and correction['physical_guards_passed']
                assert m.sha(previous/'models.json')==m.sha(old/'models.json')
                receipt=m.read(previous/'RUN.json');assert receipt['returncode']==0 and receipt['child_exit_confirmed']
                assert receipt['command'][0]==original['binary']['path'] and receipt['command'][2]==plan['path']
                row=dict(profile=[328,128],factor=saved['factor'],friction=saved['friction'],gap=saved['gap'],phase=saved['phase'],
                    timing=timing,run=m.ref(previous/'RUN.json'),returncode=0,hardware_admission=False,
                    metrics=m.ref(previous/'METRICS.json'),guards_passed=True,motion=correction['review'],
                    archive=correction['archive'],reused=m.ref(previous/'REVIEW-CORRECTION001.json'))
                rows.append(row)
                print(json.dumps(dict(case=previous.name,reused_after_review_correction=True)),flush=True)
                continue
            assert shutil.disk_usage(output).free>500_000_000
            case=output/(old.name+'--'+timing);case.mkdir()
            shutil.copyfile(old/'models.json',case/'models.json')
            assert m.sha(old/'models.json')==m.sha(case/'models.json')
            command=[original['binary']['path'],str(case/'models.json'),plan['path'],str(case/'trace.csv'),timing]
            try:receipt=m.run(command,m.R_ENV,case/'RUN.json')
            except RuntimeError:receipt=m.read(case/'RUN.json')
            row=dict(profile=[328,128],factor=saved['factor'],friction=saved['friction'],gap=saved['gap'],phase=saved['phase'],
                timing=timing,run=m.ref(case/'RUN.json'),returncode=receipt['returncode'],hardware_admission=False)
            if receipt['returncode'] in (0,2):
                summary=json.loads(receipt['stdout']);assert summary['completed'] and summary['B_always_disabled']
                endpoint=summary['go_time']+26
                assert 0<summary['C_zero_applied']-endpoint<=.004+1e-12
                assert summary['C_fd_applied']-summary['C_zero_applied']>=.1-1e-12
                assert summary['C_fd_applied']-endpoint<=.190+1e-12
                assert summary['A_fd_applied']-summary['C_off_feedback']>=5.-1e-12
                assert summary['all_off_tail']==2
                m.write(case/'METRICS.json',summary);row['metrics']=m.ref(case/'METRICS.json')
                row['guards_passed']=summary['guards_passed'];row['motion']=review(case,summary,328,128)
            row['archive']=m.ref(archive_trace(case/'trace.csv',case/'RUN.json'))
            m.write(case/'RESULT.json',row);rows.append(row)
            print(json.dumps(dict(case=case.name,guards=row.get('guards_passed'),
                physical_count=len(rows),new_count=sum(not r.get('reused') for r in rows))),flush=True)
            if not row.get('guards_passed',False):
                m.write(output/'RESULT.json',dict(completed=False,rows=rows,hardware_admission=False,
                    parent=m.ref(parent/'RESULT.json'),after=z.fresh(),source=m.ref(__file__),
                    reason='First finite physical limit/numerical failure; remaining cases not executed.'))
                raise RuntimeError('Timing candidate rejected by finite physical envelope')
    m.write(output/'RESULT.json',dict(completed=len(rows)==96,rows=rows,hardware_admission=False,
        parent=m.ref(parent/'RESULT.json'),binary=original['binary'],plan=plan,
        after=z.fresh(),source=m.ref(__file__),
        scope='Complete 96-case selected profile, geometry/friction/inertia and four timing corners. Physical envelopes and raw/native checks; mechanical performance qualification separate.'))


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--parent',required=True);ap.add_argument('--output',required=True)
    a=ap.parse_args();run(a.parent,a.output)
