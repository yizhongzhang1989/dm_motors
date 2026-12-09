"""Synthetic wire reconstruction from saved isolated source decisions, no ROS."""
import copy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
from unittest.mock import patch
from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from unloaded_runtime_context import read
import audit_b_positioning as audit


def qualify(*, commands_path, replay, output):
    output=Path(output);output.mkdir();commands=[json.loads(line)for line in Path(commands_path).open()]
    wire=[];seen=set();anchor=round(8.5*65535/25)*25/65535-12.5
    config=dict(absolute={'1':7.,'2':audit.UPPER-.0005,'3':7.},native={'1':7.,'2':anchor,'3':7.})
    def frame(kind,axis,ns,data):
        return dict(kind=kind,id=axis,ns=ns,length=8,channel=0,fd=False,brs=False,extended=False,rtr=False,error=False,data=bytes(data).hex())
    def rx(axis,ns,p,v,status):
        pp=round((p+12.5)*65535/25);vv=round((v+50)*4095/100);ff=2047
        return frame('RX',0,ns,[(status<<4)|axis,pp>>8,pp&255,vv>>4,((vv&15)<<4)|(ff>>8),ff&255,25,25])
    for row in commands:
        if row['phase']=='plan':
            ns=row['decision_feedback_ns']
            if ns not in seen:
                wire.append(rx(2,ns,row['decision_native_position'],row['decision_velocity'],1));seen.add(ns)
        if row['phase'] in ('arming','plan'):
            p=32767;v=2047;kd=1638;ff=int((row['torque']+10)*4095/20)
            wire.append(frame('TX',2,int((row['monotonic_before']+.0001)*1e9),[p>>8,p&255,v>>4,(v&15)<<4,0,kd>>4,((kd&15)<<4)|(ff>>8),ff&255]))
    stamp=min(seen)
    for a in (1,3):wire.append(rx(a,stamp,7.,-50/4095,0))
    wire.sort(key=lambda row:row['ns'])
    put(output/'SYNTHETIC-WIRE.json',dict(software_fixture=True,origin='Reconstructed from saved isolated source journal, not observed physical frames',wire=wire,config=config))
    checks=[]
    def run(name,w=wire,c=commands,expect=False,runner=None):
        directory=output/name;directory.mkdir()
        try:
            if runner is None:result=audit.wire_review(w,c,config,replay,directory)
            else:
                with patch.object(audit.subprocess,'run',return_value=runner):result=audit.wire_review(w,c,config,replay,directory)
        except (ValueError,KeyError)as error:
            if not expect:raise
            checks.append(dict(name=name,rejected=True,reason=str(error)))
        else:
            if expect:raise AssertionError(name)
            checks.append(dict(name=name,passed=True,result=result))
    run('exact_saved_governor_decisions')
    bad=copy.deepcopy(wire);next(r for r in bad if r['kind']=='TX')['data']='7fff7ff000666841'
    run('wrong_B_force_code',w=bad,expect=True)
    bad=copy.deepcopy(wire);r=next(r for r in bad if r['kind']=='RX' and bytes.fromhex(r['data'])[0]&15==3);d=bytearray.fromhex(r['data']);d[0]|=16;r['data']=d.hex()
    run('unexpected_C_enable',w=bad,expect=True)
    bad=copy.deepcopy(wire);r=next(r for r in bad if r['kind']=='RX' and bytes.fromhex(r['data'])[0]&15==2);d=bytearray.fromhex(r['data']);d[2]^=1;r['data']=d.hex()
    run('source_raw_position_mismatch',w=bad,expect=True)
    bad=copy.deepcopy(commands);r=next(r for r in bad if r['phase']=='plan');r['surface_phase']=6
    run('premature_governor_complete',c=bad,expect=True)
    bad=copy.deepcopy(commands);r=next(r for r in bad if r['phase']=='plan');r['monotonic_before']=r['decision_feedback_ns']*1e-9+.025;r['decision_feedback_age']=.025
    run('stale_decision_feedback',c=bad,expect=True)
    bad=copy.deepcopy(wire);bad[0]['fd']=True
    run('invalid_frame_envelope',w=bad,expect=True)
    bad=copy.deepcopy(wire);r=next(r for r in bad if r['kind']=='TX');r['ns']=min(seen)-100_000_000
    run('TX_without_prior_source_tuple',w=bad,expect=True)
    run('partial_compiled_replay',expect=True,runner=SimpleNamespace(returncode=0,stdout='1 exact actual phase/force/tick decisions\n',stderr=''))
    return put(output/'REVIEW.json',dict(passed=True,checks=checks,source_journal=ref(commands_path),replay=replay,
        software_fixture=True,hardware_admission=False,physical_motion_calls=0,
        scope='Saved isolated source decisions and reconstructed synthetic raw wire. No physical raw-audit qualification.'))


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--commands',required=True);parser.add_argument('--replay',required=True);parser.add_argument('--output',required=True)
    args=parser.parse_args();print(json.dumps(qualify(commands_path=args.commands,replay=ref(args.replay),output=args.output)))
