"""Explicit retained routes; predicted coordinates never replace live admission."""
from pathlib import Path
import math,sys
Q=Path(__file__).resolve().parent
sys.path.insert(0,str(Q/'adapters'))
from workflow_common import ref,read,put,checked,module
LOWER=-334.6834718193886
UPPER=-328.99126610741183
REGISTRY=Q/'POSITIONING-PACKAGES-v2.json'


def admit(key,absolute,native):
    if not all(type(x)in(int,float)and math.isfinite(x)for x in (absolute,native)):
        raise ValueError('Finite measured positions required')
    entry=read(REGISTRY)['entries'][key]
    from positioning_segment import geometry
    return geometry(entry,key,dict(snapshot={'8082':dict(state=dict(position=absolute,native_position=native))}))


def predict(group,absolute,native):
    """Fixed declared route from one fresh pose; each future stage rechecks entry."""
    if group=='initial_positive_egress':keys=['positive_short','positive_long']
    elif group=='initial_positive_continuation':
        if not .022<=UPPER-absolute<=.026:raise ValueError('Initial long-only continuation requires22..26mrad')
        keys=['positive_long']
    elif group=='positive_reentries':keys=['positive_free200']
    elif group=='positive_loaded_egress':keys=['positive_long']
    elif group=='positive_mid_outward200':keys=['positive_mid_outward200']
    elif group=='positive_bridge_only':keys=['positive_return_bridge']
    elif group=='negative_short_reentry':keys=['negative_near_short_reentry_debounced_brake']
    elif group=='negative_outward_reentry':keys=['negative_lower_outward24']
    elif group=='held_inward24':keys=['positive_near24']
    elif group=='held_outward24':keys=['positive_outward24']
    elif group=='positive_return':
        keys=[];a=absolute;n=native
        while True:
            gap=UPPER-a
            if gap>.90:key='positive_return_coarse';delta=.35
            elif .77<=gap<=.85:key='positive_return_fine';delta=.35
            elif .400<=gap<=.55:key='positive_return_bridge';delta=gap-.336
            elif .330<=gap<=.345:key='positive_return_free200';delta=gap-.200
            else:raise ValueError('No retained positive return from this measured/predicted gap')
            admit(key,a,n);keys.append(key)
            if len(keys)>16:raise ValueError('Prospective positive return cap16 exceeded')
            a+=delta;n+=delta
            if key=='positive_return_free200':break
    elif group in ('negative_reentries','cross_near'):
        keys=['negative_near_intermediate_debounced_brake','negative_near_recovery_debounced_brake']
    elif group=='cross_single_coarse':keys=['negative_coarse']
    elif group=='cross_prefix':
        keys=[];a=absolute;n=native
        while True:
            gap=a-LOWER
            if gap>.90:key='negative_coarse';delta=.32
            elif .725<=gap<=.90:key='negative_fine';delta=.325
            elif LOWER+.400<=a<=LOWER+.575:key='negative_bridge';delta=gap-.337
            else:raise ValueError('No retained cross-prefix source covers this actual/predicted gap')
            admit(key,a,n);keys.append(key)
            if len(keys)>16:raise ValueError('Original sixteen-stage chain limit exceeded')
            a-=delta;n-=delta
            if key=='negative_bridge':break
    else:raise ValueError('Explicit route group required')
    steps=[]
    for key in keys:
        admission=admit(key,absolute,native)
        steps.append(dict(key=key,predicted_absolute=absolute,predicted_native=native,admission=admission))
        if key=='positive_short':target=UPPER-.024
        elif key in ('positive_near24','positive_outward24'):target=UPPER-.024
        elif key in ('positive_return_coarse','positive_return_fine'):target=absolute+.35
        elif key=='positive_return_bridge':target=UPPER-.336
        elif key=='positive_return_free200':target=UPPER-.200
        elif key in ('positive_long','positive_free200','positive_mid_outward200'):target=UPPER-.200
        elif key=='negative_coarse':target=absolute-.32
        elif key=='negative_fine':target=absolute-.325
        elif key=='negative_bridge':target=LOWER+.337
        elif key=='negative_near_intermediate_debounced_brake':target=LOWER+.165
        else:target=LOWER+.024
        native+=target-absolute;absolute=target
    return dict(group=group,steps=steps,nominal_only=True,live_entry_required_before_every_call=True,
                predicted_terminal_absolute=absolute,predicted_terminal_native=native,automatic_retry=False)


def positive_chain(prediction,*,static_entry,static_contract,current_binding,first_trial,first_ordinal,
                   directory,phase_deadline,preparation_deadline,closed_marker):
    entries=read(REGISTRY)['entries'];steps=prediction['steps']
    if not 1<=len(steps)<=16 or any(not entries[s['key']].get('requires_positive_chain') for s in steps):
        raise ValueError('Exact retained positive chain required')
    for item in (static_entry,static_contract,current_binding):checked(item)
    stages=[]
    for i,step in enumerate(steps):
        e=entries[step['key']];trial='B'+str(first_trial+i);component=read(e['source_component'])
        stages.append(dict(kind=e['chain_kind'],key=step['key'],trial=trial,physical_invocation=first_ordinal+i,
            profile_id=component['profile_id'],source_component=e['source_component'],build=e['build'],
            review_path=str(Path(directory)/trial/'independent-audit/REVIEW.json'),
            auditor=ref(Path(e['bindings'])/'audit_b_positioning.py'),predicted_entry_gap=step['admission']['upper_clearance']))
    return dict(schema=1,kind='positive_B_route_v1',stages=stages,maximum_B_calls=len(stages),
        maximum_AB_calls=0,maximum_AC_calls=0,static_entry=static_entry,static_reference_contract=static_contract,
        initial_binding=current_binding,phase_deadline=phase_deadline,preparation_deadline=preparation_deadline,
        closed_marker=str(closed_marker),nominal_prediction_only=True,automatic_retry=False,hardware_admission=False)


def negative_chain(prediction,*,static_entry,static_contract,current_binding,first_trial,first_ordinal,
                   directory,phase_deadline,preparation_deadline,closed_marker):
    entries=read(REGISTRY)['entries'];steps=prediction['steps']
    if not 1<=len(steps)<=16 or any(not s['key'].startswith('negative_')for s in steps):
        raise ValueError('Original finite negative chain required')
    for item in (static_entry,static_contract,current_binding):checked(item)
    stages=[]
    for i,step in enumerate(steps):
        key=step['key'];entry=entries[key];component=read(entry['source_component']);trial='B'+str(first_trial+i)
        stages.append(dict(kind=key.removeprefix('negative_'),key=key,trial=trial,physical_invocation=first_ordinal+i,
            profile_id=component['profile_id'],source_component=entry['source_component'],build=entry['build'],
            review_path=str(Path(directory)/trial/'independent-audit/REVIEW.json'),
            auditor=ref(Path(entry['bindings'])/'audit_b_positioning.py'),predicted_entry_gap=step['admission']['lower_clearance']))
    return dict(schema=1,kind='small_positive_B_route_v1'if [s['key']for s in steps]==['negative_lower_outward24']else 'negative_B_route_v1',stages=stages,maximum_B_calls=len(stages),maximum_AB_calls=0,
        maximum_AC_calls=0,static_entry=static_entry,static_reference_contract=static_contract,initial_binding=current_binding,
        phase_deadline=phase_deadline,preparation_deadline=preparation_deadline,closed_marker=str(closed_marker),
        nominal_prediction_only=True,automatic_retry=False,hardware_admission=False)


def checkpoint(previous_review,static_entry,current_binding):
    """Same original A/C reference across the restored cross-prefix checkpoint."""
    prior=read(previous_review)
    if (prior.get('passed') is not True or prior.get('normal_positioning_completed') is not True
            or prior['static_entry']!=static_entry or prior['current_binding']!=current_binding):
        raise ValueError('Cross-chain checkpoint lacks exact successful restored predecessor')
    for key in ('task','terminal','restoration','current_fresh','current_binding'):checked(prior[key])
    task=read(prior['task']);phase=read(task['execution_contract']);chain=read(phase['positioning_chain'])
    stage=chain['stages'][phase['positioning_stage']]
    if (phase['positioning_stage']!=len(chain['stages'])-1 or stage['kind']!='bridge'
            or ref(Path(stage['review_path']))!=previous_review or stage['auditor']!=prior['auditor']
            or task['trial_id']!=stage['trial'] or chain['static_entry']!=static_entry):
        raise ValueError('Checkpoint must be actual final bridge audit of the original prefix')
    return dict(passed=True,predecessor=previous_review,static_entry=static_entry,current_binding=current_binding,
                original_pose_ref_preserved=True,hardware_calls=0)
