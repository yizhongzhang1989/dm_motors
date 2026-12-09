"""Offline component replay on342; never reclassifies it as a moving event."""
import argparse
import copy
import importlib.util
import json
from pathlib import Path


def replay(auditor,manifest):
    spec=importlib.util.spec_from_file_location('contact_saved_component_replay',auditor)
    a=importlib.util.module_from_spec(spec);spec.loader.exec_module(a)
    require=a.check
    require(a.ACTUAL_AUDIT_BOUND is False,'Replay must use unbound preparation')
    try:a.run_saved({}, {}, a.core.Audit())
    except ValueError as e:require('unbound' in str(e),'Full audit must reject before opening inputs')
    else:raise AssertionError('Unbound full audit was accepted')
    m=a.read_json(manifest);_,files=a.input_files(m)
    config=a.read_json(files['config.json']);parent=a.read_json(files['result.json'])
    producer=a.read_json(files['producer-summary.json'])
    mc=a.read_json(a.ac.checked(config['monitor_config']))
    start=parent['start'];end=start+26.
    reads=a.core.Audit()
    commands=a.saved_rows(files['commands.jsonl'],reads)
    targets={axis:[] for axis in (1,2,3)}
    for r in a.saved_rows(files['data/targets.jsonl'],reads):targets[r['axis']].append(r)
    controls=a.saved_rows(files['data/control.jsonl'],reads);replies=a.saved_rows(files['data/replies.jsonl'],reads)
    def pubs(cmds,event_end):
        check=a.core.Audit()
        result=a.c_publications(cmds,targets,controls,replies,producer,config,start,files['C-plan.csv'],check,True,event_end)
        return result,check
    original,clean=pubs(commands,end);require(not clean.failures,'Recorded publication prefix regression')
    _,late=pubs(commands,end-.005)
    require(late.failures.get('C_source_NEUTRAL_log',0)>0,'A5ms early declared event cannot accept old neutral')
    wrong=copy.deepcopy(commands);wrong[-1],wrong[-2]=wrong[-2],wrong[-1]
    _,after=pubs(wrong,end)
    require(after.failures.get('C_setpoint_after_selected_NEUTRAL',0)>0,'Setpoint after neutral accepted')
    identities={r['identity']['motor_id']:r['identity'] for r in mc['axes']}
    sources={1:config['controller_source'],2:config['controller_source'],3:config['c_source']}
    audit=a.core.Audit()
    _,_,registers=a.wire_index(a.saved_rows(files['data/wire.jsonl'],audit),identities,audit)
    rows=a.saved_rows(files['data/observations.jsonl'],audit)
    outputs=a.saved_rows(files['data/output_observations.jsonl'],audit)
    duration=19.1;event_end=start+duration
    native=a.native_transactions(rows,outputs,registers,identities,sources,
        mc['bus_identity']['epoch'],start,audit,event_end,True,event_end)
    require(not audit.failures,'Real native transaction prefix regression')
    for axis in (1,3):
        phases=native[axis]['phases']
        require(len(phases)==4 and phases[-1]['begin']==8. and
            phases[-1]['end']==event_end-start and all(r['qualified'] for r in phases),
            'Native phases must truncate at declared19.1s prefix')
    return dict(unbound_full_execution_rejected=True,publication_342_prefix=original,
        late_declared_event_rejected=True,post_neutral_point_rejected=True,
        native_342_prefix={str(a):native[a] for a in (1,3)},auditor=a.ac.reference(auditor) if hasattr(a.ac,'reference') else
        dict(path=str(auditor),sha256=a.ac.sha(auditor)),
        manifest=dict(path=str(manifest),sha256=a.ac.sha(manifest)),hardware_admission=False,
        scope='Recorded342 publication/native components only;26s source replay is a regression,19.1s native prefix is a synthetic audit boundary. Neither claims a moving event or requalifies342.')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('auditor',type=Path);p.add_argument('manifest',type=Path);p.add_argument('output',type=Path)
    args=p.parse_args();result=replay(args.auditor,args.manifest)
    text=json.dumps(result,indent=2,allow_nan=False)
    with args.output.open('x') as f:f.write(text+'\n')
    print('Unbound refusal,342 publication regression, two deadline/order negatives and event-truncated native prefix passed')
