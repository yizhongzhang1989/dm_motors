"""Freeze retained scoring algorithms with explicit per-task data bindings."""
import ast
from pathlib import Path
import shutil

from build_unloaded_runtime import reference,functions
from prepare_unloaded_profile import put


def once(text,old,new):
    if text.count(old)!=1:raise ValueError('One retained adapter site required: '+old)
    return text.replace(old,new)


def build(output,workspace,*,native_alignment=None):
    output,workspace=Path(output),Path(workspace)
    alignment_module = 'native_release_alignment'
    if native_alignment is not None:
        from direct_loaded_evaluation import validate_native_alignment_policy
        policy = validate_native_alignment_policy(native_alignment)
        if policy['version'] == 'native_received_code_bracket_witness_v1':
            alignment_module = 'native_bracket_release_alignment'
    output.mkdir();(output/'helpers').mkdir()
    old=workspace/'session1589ab-positive-direct-loaded-cycle001'
    recent=workspace/'session1601-unloaded-paired-active001'
    tools=Path(__file__).parent
    helpers=[old/'held_assessment_variable_d.py',old/'window_load_variable_d.py',old/'python-candidate/loaded_source_hold.py',old/'nearface_approach.py']
    for p in helpers:shutil.copyfile(p,output/'helpers'/p.name)
    closure=put(output/'HELPER-CLOSURE.json',dict(files=[reference(p)for p in (output/'helpers').glob('*.py')],originals=[reference(p)for p in helpers],hardware_admission=False))
    for name in ('direct_loaded_evaluation.py','unloaded_runtime_context.py','build_unloaded_runtime.py'):
        shutil.copyfile(tools/name,output/name)
    inputs={};evaluators={};comparisons=[]
    for role,filename,marker in [
        ('raw','audit_AB798.py',"'Offline original-sample audit"),
        ('replay','extract_AB798.py','from pathlib import Path\nimport bisect, csv'),
        ('held','held772.py','from pathlib import Path\nimport json, sys, time'),
        ('release','primary772.py','import numpy as np'),
        ('approach','approach772.py','from pathlib import Path\nimport hashlib, json'),
        ('loaded_input','loaded_input772.py',"result=read(A/'ACTUAL772")]:
        source=recent/filename if role in('raw','replay')else old/'AB772'/filename
        original=source.read_text();body=original[original.index(marker):];numeric_original=body
        # Stable artifact names are task-relative, never copied trial identities.
        for token in ('798','772'):
            for oldname,newname in [(f'ACTUAL{token}-PHYSICAL-REVIEW001.json','PHYSICAL-REVIEW.json'),
                (f'AB{token}-samples.npz','samples.npz'),(f'ACTUAL{token}-HELD001.json','HELD.json'),
                (f'ACTUAL{token}-PRIMARY-PERFORMANCE001.json','PRIMARY-PERFORMANCE.json'),
                (f'ACTUAL{token}-APPROACH001.json','APPROACH.json'),(f'ACTUAL{token}-LOADED-INPUT001.json','LOADED-INPUT.json'),
                (f'replay{token}','replay')]:body=body.replace(oldname,newname)
        body=body.replace("str(D / 'supervisor')","str(_CURRENT['supervisor'])").replace("str(D/'supervisor')","str(_CURRENT['supervisor'])")
        body=body.replace("str(W/'session1599-observation-sender-fix001/runtime/active/supervisor')","str(_CURRENT['supervisor'])")
        if role=='held':
            body=once(body,"str(Q.parent)","str(_CURRENT['helpers'])")
            body=once(body,"read(W / 'session1589ab-ACTUAL-AB772-INTENT.json')","read(_CURRENT['physical_intent'])")
        if role=='release':
            body=once(body,"assert (params['stiffness'],params['local_damping'],params['coupling_damping'])==(20.,.8,.35)",
                      "assert params==_CURRENT['parameters']")
            body=once(body,"str(Q/'python-candidate'),str(Q)","str(_CURRENT['helpers'])")
            body=once(body,"Q/'HELD-SCORER-CLOSURE001.json'","_CURRENT['helper_closure']")
            body=once(body,"Q/'python-candidate/loaded_source_hold.py'","_CURRENT['helpers']/'loaded_source_hold.py'")
            body=once(body,"trial='AB772'","trial=_CURRENT['trial']")
            if native_alignment is not None:
                # Only the native observation construction changes. Retain the
                # original endpoint checks and the independent output81 path.
                body=once(body,"releases={};brackets={}",
                          "from "+alignment_module+" import align as align_native\n"
                          "alignment_policy=read(_CURRENT['native_alignment']['path'])\n"
                          "assert require_predeclared([(_CURRENT['native_alignment'],alignment_policy)],read(D/'ROOT-ADMISSION001.json'),src['started'])\n"
                          "releases={};brackets={};native_alignment_audits={}")
                body=once(body,"  scores[kind]=release(grid-origin,pos,",
                          "  if kind=='native':grid,pos,native_alignment_audits[name]=align_native(data,origin,end)\n"
                          "  scores[kind]=release(grid-origin,pos,")
                body=once(body,"release=releases,endpoint_brackets=brackets,",
                          "release=releases,endpoint_brackets=brackets,native_alignment=_CURRENT['native_alignment'],native_alignment_audits=native_alignment_audits,")
        if role=='approach':
            body=once(body,"str(Q)","str(_CURRENT['helpers'])")
            body=body.replace("Q / 'NEARFACE-APPROACH-CONTRACT001.json'","_CURRENT['approach_contract']")
            body=once(body,"contract['only_trial'] == 'AB772'","contract['only_trial'] == _CURRENT['trial']")
            body=once(body,"Q / 'nearface_approach.py'","_CURRENT['helpers'] / 'nearface_approach.py'")
        # None of these binding edits may change a numeric function body.
        before=functions(numeric_original);after=functions(body)
        assert before==after,(role,set(before)^set(after),[k for k in before if before[k]!=after.get(k)])
        prefix="from pathlib import Path\nimport sys,json,time,hashlib,subprocess\n"
        prefix+="sys.path.insert(0,str(Path(__file__).resolve().parent))\nsys.path.insert(1,"+repr(str(tools))+")\nfrom direct_loaded_evaluation import load,read,ref,put\n"
        prefix+="_CURRENT=load("+repr(role)+",__file__)\n"
        prefix+='\n'.join(name+"=_CURRENT["+repr(key)+"]"for name,key in [('W','workspace'),('N','root'),('R','repository'),('T','tools'),('D','task'),('Q','phase'),('A','trial_directory')])+'\n'
        if role=='release':prefix+="SPEC=read(_CURRENT['scoring_contract'])\n"
        script=prefix+body;ast.parse(script);target=output/(role+'.py');target.write_text(script)
        inputs[role]=reference(source);evaluators[role]=reference(target)
        comparisons.append(dict(role=role,numeric_function_bodies_unchanged=True,source=reference(source),current=reference(target)))
    extra={}
    if native_alignment is not None:
        from direct_loaded_evaluation import validate_native_alignment_policy
        validate_native_alignment_policy(native_alignment)
        extra=dict(native_alignment=native_alignment,
                   observation_change=policy['version']+'; original numeric functions and output81 alignment unchanged')
    return put(output/'BUILD.json',dict(passed=True,builder=reference(__file__),inputs=inputs,evaluators=evaluators,
        comparisons=comparisons,helper_closure=closure,files=[reference(p)for p in output.rglob('*.py')],
        scope='Per-task read-only binding replaces cancelled trial paths; scoring algorithms and numeric thresholds retained.',
        hardware_admission=False,full_entry_qualified=False,**extra))
