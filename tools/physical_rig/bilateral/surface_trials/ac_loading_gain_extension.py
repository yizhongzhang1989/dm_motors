"""Extend only the saved P328/D128 offline candidate across gap states."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import sys

from ac_loading_gain_screen import review
from trace_archive import archive_trace


def extend(parent, output):
    N=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop')
    sys.path.insert(0,str(N))
    import root_session96_C_event_enabled_support as z
    m=z.m;parent=Path(parent).resolve();output=Path(output).resolve()
    result=m.read(parent/'RESULT.json');assert result['completed'] and not result['hardware_admission']
    closure=m.read(result['closure']['path'],result['closure']['sha256'])
    assert m.ref(result['binary']['path'])==result['binary']
    assert all(m.sha(p)==h for p,h in closure['dependencies'].items())
    selection=m.read(result['selection']['path'],result['selection']['sha256'])
    plan=selection['plans']['P328-D128'];assert m.ref(plan['path'])==plan
    output.mkdir();m.write(output/'BEFORE.json',z.fresh())
    m.write(output/'INTENT.json',dict(parent=m.ref(parent/'RESULT.json'),source=m.ref(__file__),
        candidate=[328,128],additional_geometry='Original gap phase -1/+1 and zero gap phase0; phase0 original gap reused by exact reference.',
        full_matrix='J1/J4, original/zero/Stribeck; nominal stop. Other stop timing corners remain pending.',
        hardware_admission=False))
    rows=[]
    for saved in result['rows']:
        if saved['profile']!=[328,128]:continue
        original=Path(saved['run']['path']).parent
        row=copy.deepcopy(saved);row.update(gap='original',phase=0,reused=m.ref(original/'RESULT.json'))
        rows.append(row)
        base=m.read(original/'models.json')
        for gap,phase in (('original',-1),('original',1),('zero',0)):
            assert shutil.disk_usage(output).free>700_000_000
            case=output/(original.name+f'-{gap}-phase{phase}');case.mkdir()
            model=copy.deepcopy(base);model['ac_initial_gap_phase']=phase
            if gap=='zero':model['couplings']['ac']['half_gap']=0.
            m.write(case/'models.json',model)
            command=[result['binary']['path'],str(case/'models.json'),plan['path'],str(case/'trace.csv'),'0']
            try:run=m.run(command,m.R_ENV,case/'RUN.json')
            except RuntimeError:run=m.read(case/'RUN.json')
            row=dict(profile=[328,128],factor=saved['factor'],friction=saved['friction'],gap=gap,phase=phase,
                run=m.ref(case/'RUN.json'),returncode=run['returncode'],hardware_admission=False)
            if run['returncode'] in (0,2):
                summary=json.loads(run['stdout']);assert summary['completed'] and summary['B_always_disabled']
                m.write(case/'METRICS.json',summary);row['metrics']=m.ref(case/'METRICS.json')
                row['guards_passed']=summary['guards_passed'];row['motion']=review(case,summary,328,128)
            row['archive']=m.ref(archive_trace(case/'trace.csv',case/'RUN.json'))
            m.write(case/'RESULT.json',row);rows.append(row)
            print(json.dumps(dict(case=case.name,guards=row.get('guards_passed'),
                uniform=row.get('motion',{}).get('all_uniform'))),flush=True)
            if not row.get('guards_passed',False):
                m.write(output/'RESULT.json',dict(completed=False,rows=rows,hardware_admission=False,
                    parent=m.ref(parent/'RESULT.json'),after=z.fresh(),source=m.ref(__file__),
                    reason='First finite physical limit/numerical failure; remaining cases not executed.'))
                raise RuntimeError('Candidate rejected by finite physical envelope')
    m.write(output/'RESULT.json',dict(completed=len(rows)==24,rows=rows,hardware_admission=False,
        parent=m.ref(parent/'RESULT.json'),after=z.fresh(),source=m.ref(__file__),
        scope='Complete nominal-stop geometry sensitivity only. No hardware admission or motion-release stability qualification.'))


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--parent',required=True);ap.add_argument('--output',required=True)
    a=ap.parse_args();extend(a.parent,a.output)
