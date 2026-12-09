"""Freeze unchanged burden metrics with the explicit bounded-source audit."""
import ast
from pathlib import Path
import shutil
from build_unloaded_runtime import reference, functions
from prepare_unloaded_profile import put
from build_bounded_unloaded_return_source import replace_one


def freeze_dependencies(output, root, inputs):
    """Close imports after generating entry points, without replacing frozen files."""
    pending = list(output.glob('*.py'))
    visited = set()
    while pending:
        source = pending.pop()
        if source in visited:
            continue
        visited.add(source)
        tree = ast.parse(source.read_text())
        names = []
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                names.extend(n.name.split('.')[0] for n in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                names.append(node.module.split('.')[0])
            elif (isinstance(node, ast.Constant) and isinstance(node.value, str)
                    and node.value.endswith('.json') and '/' not in node.value):
                data = root / node.value
                target = output / node.value
                if data.is_file() and not target.exists():
                    shutil.copyfile(data, target)
                    inputs.append(reference(data))
        for name in names:
            local = root / (name + '.py')
            target = output / (name + '.py')
            if target.exists():
                pending.append(target)
            elif local.is_file():
                shutil.copyfile(local, target)
                inputs.append(reference(local))
                pending.append(target)


def build(output, workspace):
    output,workspace=Path(output),Path(workspace);output.mkdir()
    root=Path(__file__).parent
    selected=('score_unloaded_burden_scope','score_unloaded_baseline','unloaded_burden_capture',
        'unloaded_burden_evidence','unloaded_burden_following','unloaded_following_scope',
        'audit_bounded_unloaded_return','bounded_unloaded_evaluation','compare_unloaded_damping')
    queue=list(selected);copied=set();inputs=[]
    while queue:
        name=queue.pop()
        if name in copied:continue
        source=root/(name+'.py')
        if not source.exists():continue
        copied.add(name);shutil.copyfile(source,output/source.name);inputs.append(reference(source))
        for node in ast.walk(ast.parse(source.read_text())):
            if isinstance(node,ast.Import):queue.extend(n.name.split('.')[0] for n in node.names)
            elif isinstance(node,ast.ImportFrom) and node.module:queue.append(node.module.split('.')[0])
    (output/'selected_unloaded_profile.py').write_text(
        'from free_burden_start_reverse26 import *\n'
        'from bounded_unloaded_return26 import target_at, entry, PROFILE_ID, PROTOCOL, FACE, P_CODE, gain_code\n')
    # Include locally loaded acceptance data as well as Python imports.
    for name in copied:
        for node in ast.walk(ast.parse((root/(name+'.py')).read_text())):
            if (isinstance(node,ast.Constant) and isinstance(node.value,str)
                    and node.value.endswith('.json') and '/' not in node.value
                    and (root/node.value).is_file() and not (output/node.value).exists()):
                shutil.copyfile(root/node.value,output/node.value);inputs.append(reference(root/node.value))
    comparisons=[]
    for name in ('score_unloaded_burden_scope','score_unloaded_baseline','unloaded_burden_capture',
                 'unloaded_burden_evidence','unloaded_burden_following'):
        p=output/(name+'.py');original=p.read_text();text=original
        text=text.replace('import free_burden_start_reverse26 as profile','import selected_unloaded_profile as profile')
        text=text.replace('from free_burden_start_reverse26 import (','from selected_unloaded_profile import (')
        if name=='unloaded_burden_capture':
            marker="    clock = [float(row['time']) for row in plan]\n"
            text=replace_one(text,marker,marker+'''    import audit_bounded_unloaded_return as projection_auditor
    projection=read(spec['source_projection'])
    if (not contains_ref(audit,spec['source_projection']) or projection.get('passed') is not True
            or projection['source']!=reference(Path(projection_auditor.__file__))
            or projection['commands']!=spec['commands'] or projection['plan']!=spec['source_plan']
            or projection['summary']!=spec['source_summary']
            or projection['rows']!=sum(c['phase']!='neutral' for c in commands)
            or projection['maximum_bound']>.65):
        raise ValueError('Exact raw-audit-bound source projection proof required')
    checked(projection['source_bundle']);checked(projection['replayed']);checked(projection['run'])
''')
            text=replace_one(text,"any(command[k] != float(plan[index][k]) for k in fields)",
                "(command['declared_position'] != float(plan[index]['position']) or any(command[k] != float(plan[index][k]) for k in fields[1:]))")
        before,after=functions(original),functions(text)
        allowed={'load_capture'} if name=='unloaded_burden_capture' else set()
        assert before.keys()==after.keys() and all(before[k]==after[k] for k in before if k not in allowed)
        p.write_text(text);comparisons.append(dict(module=name,numeric_functions_unchanged=True,changed_functions=sorted(allowed)))
    evaluators={}
    for role,source,marker in (
        ('active_raw',workspace/'session1601-unloaded-paired-active001/audit_AB798.py',"'Offline original-sample audit"),
        ('replay',workspace/'session1601-unloaded-paired-active001/extract_AB798.py','from pathlib import Path\nimport bisect, csv')):
        original=source.read_text();body=original[original.index(marker):]
        for old,new in [('ACTUAL798-PHYSICAL-REVIEW001.json','PHYSICAL-REVIEW.json'),
                        ('AB798-samples.npz','samples.npz'),('replay798','replay')]:body=body.replace(old,new)
        body=body.replace("str(W/'session1599-observation-sender-fix001/runtime/active/supervisor')","str(_CURRENT['supervisor'])")
        if role=='replay':
            body=replace_one(body,
                "sys.path[:0] = [str(W), str(N), '/home/robot/Documents/dm_motors/tools/physical_rig/bilateral/surface_trials']",
                "sys.path[:0] = [str(_CURRENT['supervisor']), str(_CURRENT['tools'])]")
        if role=='active_raw':
            body=replace_one(body,'ALLOWED_D = {PROFILE.D_CODE}',
                'ALLOWED_D = {PROFILE.D_CODE}\nALLOWED_P = {PROFILE.gain_code(i)*500/4095 for i in range(13001)}')
            body=replace_one(body,'assert kp == PROFILE.P_CODE * 500 / 4095 and round(kd * 4095 / 5) in ALLOWED_D',
                'assert kp in ALLOWED_P and round(kd * 4095 / 5) in ALLOWED_D')
            needle="plan = list(csv.DictReader(Path(sel['plan']['path']).open()))"
            body=replace_one(body,needle,
                "from audit_bounded_unloaded_return import verify as verify_projection\n"
                "projection=verify_projection(sel['plan'],ref(O/'commands.jsonl'),ref(O/'producer-summary.json'),_CURRENT['source_bundle'],_CURRENT['trial_directory']/'SOURCE-PROJECTION')\n"+needle)
            body=replace_one(body,"for k in ('position', 'velocity', 'kp', 'kd', 'torque')",
                "for k in ('velocity', 'kp', 'kd', 'torque')")
            body=replace_one(body,'source_guard_verified=guard_count,','source_projection=projection, source_guard_verified=guard_count,')
        assert functions(body)==functions(original[original.index(marker):])
        header="from bounded_unloaded_evaluation import load\n_CURRENT=load("+repr(role)+",__file__)\n"
        # The retained replay tail uses these preparation helpers from its old header.
        if role=='replay':header+='from build_unloaded_runtime import reference as ref\nfrom unloaded_runtime_context import read as read_ref\nfrom prepare_unloaded_profile import put\nimport json,subprocess\nfrom pathlib import Path\nread=lambda p:json.loads(Path(p).read_text())\n'
        target=output/(role+'.py');target.write_text(header+body);evaluators[role]=reference(target);inputs.append(reference(source))
    source=workspace/'session1600-unloaded-sender-cohort001/AC092/audit_AC092.py';original=source.read_text()
    body=original[original.index('read=lambda p:'):]
    body=replace_one(body,"for row in commands:\n if row['phase']=='neutral':continue\n want=plan[bisect.bisect_right(pt,row['sample_elapsed'])-1];assert all(row[k]==float(want[k])for k in ['position','velocity','kp','kd','torque'])",
        "from audit_bounded_unloaded_return import verify as verify_projection\nprojection=verify_projection(config['plan'],ref(h/'commands.jsonl'),ref(h/'producer-summary.json'),_CURRENT['source_bundle'],q/'SOURCE-PROJECTION')")
    body=replace_one(body,"f=z.fresh();write(q/'POST-ACTUAL-FRESH001.json',f)","f=read(_CURRENT['fresh'])")
    body=body.replace("'AC092-samples.npz'","'samples.npz'").replace("'AC092-PHYSICAL-REVIEW001.json'","'PHYSICAL-REVIEW.json'")
    body=replace_one(body,"trial='AC092'","trial=_CURRENT['trial']")
    body=replace_one(body,'physical_total=528,private_total=220,','source_projection=projection,')
    body=replace_one(body,'current_core="unloaded_AC092_restoration"','current_core="selected_unloaded_restoration"')
    body=replace_one(body,"fresh=ref(q/'POST-ACTUAL-FRESH001.json')","fresh=ref(_CURRENT['fresh'])")
    assert functions(body)==functions(original[original.index('read=lambda p:'):])
    header='''from bounded_unloaded_evaluation import load
_CURRENT=load('passive_raw',__file__)
from pathlib import Path
import sys,json,hashlib,math,bisect,time,collections
import numpy as np
w=_CURRENT['workspace'];q=_CURRENT['trial_directory'];d=_CURRENT['task'];h=_CURRENT['capture_directory'];t=_CURRENT['tools']
sys.path[:0]=[str(_CURRENT['supervisor']),str(t)]
import ac_raw_capture as raw
from signed_loading_audit import verify_guards
'''
    target=output/'passive_raw.py';target.write_text(header+body);evaluators['passive_raw']=reference(target);inputs.append(reference(source))
    # Generated raw/replay entry points have imports absent from the initial
    # metric-module seeds. Freeze their complete local closure as well.
    freeze_dependencies(output, root, inputs)
    for p in output.glob('*.py'):ast.parse(p.read_text())
    return put(output/'BUILD.json',dict(passed=True,builder=reference(__file__),inputs=inputs,
        evaluators=evaluators,files=[reference(p) for p in sorted(output.iterdir()) if p.suffix in ('.py','.json')],
        comparisons=comparisons,numerical_limits_and_windows_unchanged=True,
        no_historical_credit=True,hardware_admission=False))
