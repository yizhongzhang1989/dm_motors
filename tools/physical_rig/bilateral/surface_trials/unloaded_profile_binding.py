"""Bind the fixed unloaded profile into one isolated runtime directory.

This prepares files only. Live process identity, native epoch, core transition,
controller readback and normal recovery admission remain separate requirements.
The qualified source directories and the phase INITIAL are never changed.
"""
import ast
import csv
import hashlib
import json
from pathlib import Path
import re
import free_burden_start_reverse26 as profile


def reference(path):
    p = Path(path).resolve()
    return dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def assignment(text, name, value):
    pattern = r'^'+re.escape(name)+r'\s*=\s*.*$'
    result, count = re.subn(pattern, name+' = '+repr(value), text, flags=re.MULTILINE)
    if count != 1:
        raise ValueError('Exactly one declared binding required: '+name)
    ast.parse(result)
    return result


def bind(*, source, destination, role, positions, native_C, parameters, identity_mapping=None):
    source, destination = Path(source), Path(destination)
    if role not in ('active', 'passive') or destination.exists():
        raise ValueError('One new active/passive runtime directory required')
    if not source.is_dir() or source.resolve() == destination.resolve():
        raise ValueError('Qualified existing source bundle required')
    geometry = profile.entry(positions)
    if not profile.finite(native_C):
        raise ValueError('Finite actual native C coordinate required')
    anchor = round((native_C+12.5)/profile.POSITION_BIN)
    if abs(anchor*profile.POSITION_BIN-12.5-native_C) > 1e-9:
        raise ValueError('Native compact C code required; no absolute-coordinate substitution')
    if (parameters['stiffness'] != 20. or (parameters['local_damping'], parameters['coupling_damping'])
            not in ((.8,.35),(1.5,.35),(.8,.15))):
        raise ValueError('Only the frozen baseline or one separate damping change')
    mapping = identity_mapping or {}
    if any(not a or not isinstance(a,str) or not isinstance(b,str) for a,b in mapping.items()):
        raise ValueError('Explicit nonempty identity substitutions required')
    pattern = re.compile('|'.join(re.escape(k) for k in sorted(mapping,key=len,reverse=True))) if mapping else None
    destination.mkdir(parents=True)
    inputs, changed = [], []
    for path in source.rglob('*.py'):
        relative = path.relative_to(source)
        target = destination/relative;target.parent.mkdir(parents=True,exist_ok=True)
        original = path.read_text()
        text = pattern.sub(lambda m:mapping[m[0]],original) if pattern else original
        ast.parse(text);target.write_text(text);inputs.append(reference(path))
        if text != original:changed.append(str(relative))
    rows = [profile.target_at(i,anchor,geometry['clearance']) for i in range(13001)]
    for i, row in enumerate(rows):
        displacement = profile.displacement(i/500.,geometry['clearance'])
        for axis,sign in ((1,-1),(3,1)):
            for uncertainty in (-profile.POSITION_BIN,profile.POSITION_BIN):
                profile.physical_sample(axis,positions[axis]+sign*displacement+uncertainty,
                                        positions[axis],sign*profile.NOMINAL_SPEED_MAX)
    plan = destination/'C-plan.csv'
    with plan.open('x') as stream:
        fields = ['time','axis','position','velocity','kp','kd','torque']
        writer = csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        for i,row in enumerate(rows):writer.writerow(dict(time=i/500.,axis=3,**{k:row[k] for k in fields[2:]}))
    envelope = destination/'ab_torque120dwell_envelope.py'
    text = envelope.read_text()
    for name,value in [('ANCHOR',anchor),('DISTANCE',geometry['clearance']),('PLAN_SHA',reference(plan)['sha256'])]:
        text = assignment(text,name,value)
    envelope.write_text(text);changed.append(envelope.name)
    if role == 'passive':
        adapter = destination/'passive_current_input_p82_cycle26.py'
        text = adapter.read_text()
        for name,value in [('ENTRY_ANCHOR',anchor)]:
            text = assignment(text,name,value)
        adapter.write_text(text);changed.append(adapter.name)
    else:
        contract = destination/'trial_contract.py'
        text = assignment(contract.read_text(),'FIXED',parameters)
        text = assignment(text,'PLAN_SHA',reference(plan)['sha256'])
        contract.write_text(text);changed.append(contract.name)
    result = dict(role=role,source=str(source),destination=str(destination),profile=reference(Path(profile.__file__)),
                  inputs=inputs,changed_files=sorted(set(changed)),identity_mapping=mapping,
                  plan=reference(plan),anchor=anchor,native_C=native_C,positions=positions,geometry=geometry,
                  parameters=parameters,source_rows=13001,original_source_bundle_modified=False,
                  current_processes_bound=False,current_epoch_bound=False,normal_restore_bound=False,
                  hardware_admission=False)
    (destination/'PROFILE-BINDING.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result
