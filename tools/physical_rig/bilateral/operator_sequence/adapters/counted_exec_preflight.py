"""Actual fresh exec import/selection boundary; denies I/O and writes."""
from pathlib import Path
import argparse,json,os,subprocess,sys,time
from workflow_common import ref,read,put,selection,ordinal,HERE


def deny(event,args):
    if event.startswith('socket.') or event in ('subprocess.Popen','os.system','os.exec','os.fork','os.posix_spawn'):
        raise RuntimeError('Preflight forbids network/process execution')
    if event=='import' and str(args[0]).split('.')[0] in ('rclpy','rclcpp','can'):
        raise RuntimeError('Preflight forbids hardware imports')
    if event=='open':
        path,mode,flags=args
        if (isinstance(path,(str,bytes)) and os.fsdecode(path).startswith(('/proc/','/dev/'))
                or flags&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND)):
            raise RuntimeError('Preflight forbids device access and file writes')


def child(contract,expected_pid):
    sys.addaudithook(deny)
    import case_execution
    import run_case_stage
    import stage_contact
    c,family,directory=selection(contract)
    if os.getpid()!=expected_pid:raise ValueError('Interpreter exec did not preserve PID')
    return dict(passed=True,contract=contract,pid=os.getpid(),expected_pid=expected_pid,
        family=c['family'],ordinal=ordinal(c),helper=ref(__file__),
        modules=[ref(m.__file__) for m in [case_execution,run_case_stage,stage_contact]],
        no_write_or_hardware_audit_hook=True,ROS_initialized=False,physical_calls=0)


def run(contract,environment,output):
    c,_,_=selection(contract)
    code="import os,sys;sys.path.insert(0,sys.argv[1]);os.execv('/usr/bin/python3',['/usr/bin/python3','-B',sys.argv[2],'--child','--contract',sys.argv[3],'--sha256',sys.argv[4],'--expected-pid',str(os.getpid())])"
    command=['/usr/bin/python3','-B','-c',code,c['selected_tooling'],str(HERE/'counted_exec_preflight.py'),contract['path'],contract['sha256']]
    result=subprocess.run(command,env=environment,capture_output=True,text=True,timeout=30)
    value=dict(passed=False,at=time.monotonic(),source=ref(__file__),contract=contract,
        returncode=result.returncode,stdout=result.stdout,stderr=result.stderr,hardware_calls=0)
    if result.returncode==0:
        value['result']=json.loads(result.stdout)
        value['passed']=value['result']['passed'] is True and value['result']['contract']==contract
    receipt=put(output,value)
    if not value['passed']:raise RuntimeError('Fresh exec entry failed: '+result.stderr)
    return receipt


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--child',action='store_true',required=True)
    p.add_argument('--contract',required=True);p.add_argument('--sha256',required=True);p.add_argument('--expected-pid',type=int,required=True)
    a=p.parse_args();print(json.dumps(child(dict(path=a.contract,sha256=a.sha256),a.expected_pid)))
