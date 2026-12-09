"""Actual prepared owner prefix; saved fresh data, isolated writes, no ROS I/O."""
import ast,copy,hashlib,json,os,sys
from pathlib import Path
from unittest.mock import patch
Q=Path(sys.argv[1]).resolve().parent
CONTRACT_PATH=Path(sys.argv[1]).resolve()
def ref(p):p=Path(p);return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def read(p):return json.loads(Path(p).read_text())
config=read(os.environ['DM_UNLOADED_TASK_CONFIG']);owner=Path(config['owner_bundle']['path']).parent;task=Path(config['task_directory'])
sys.path[:0]=[str(owner),config['supervisor'],str(Path(config['current_wrapper']['path']).parent)]
import unloaded_task_context as context
execution_reference=ref(task/'EXECUTION.json')
sys.argv=[str(Path(__file__).resolve()),'--execution',execution_reference['path'],
    '--execution-sha256',execution_reference['sha256']]
context.prepare_imports();context.execution();z=context.current_wrapper()
saved=read(Q/'MAIN-PREGO-FRESH.json');sandbox=Q/'main-prefix-sandbox';sandbox.mkdir()
import coherent_entry_snapshot as coherent
original_acquire=coherent.acquire;original_open=Path.open;calls={'saved_fresh':0,'isolated_guard':0,'isolated_acquisition':0}
def fresh():calls['saved_fresh']+=1;return copy.deepcopy(saved)
def opener(path,*args,**kwargs):
 if path==task/'TRIAL-GUARD-INTENT.json':
  calls['isolated_guard']+=1;path=sandbox/'TRIAL-GUARD-INTENT.json'
 return original_open(path,*args,**kwargs)
def acquire(f,verify,directory,**kwargs):
 assert Path(directory)==task/'TRIAL-ENTRY-ACQUISITION';calls['isolated_acquisition']+=1
 return original_acquire(f,verify,sandbox/'TRIAL-ENTRY-ACQUISITION',**kwargs)
def deny(event,args):
 if event.startswith(('socket.','subprocess.')) or event in ('os.system','os.fork','os.posix_spawn','os.exec'):
  raise RuntimeError('Main prefix forbids network/process creation')
 if event in ('open','os.mkdir','os.rename','os.remove','os.rmdir'):
  path=args[0]
  if isinstance(path,(str,bytes)):
   p=Path(os.fsdecode(path))
   if str(p).startswith('/dev/'):raise RuntimeError('Main prefix forbids device access')
   writing=(event!='open' or args[2]&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND))
   if writing and p!=sandbox and sandbox not in p.parents:raise RuntimeError('Main prefix forbids writes outside its isolated evidence directory')
program=owner/'run_active.py';tree=ast.parse(program.read_text());prefix=[]
for node in tree.body:
 if isinstance(node,ast.Expr)and isinstance(node.value,ast.Call)and isinstance(node.value.func,ast.Attribute)and isinstance(node.value.func.value,ast.Name)and node.value.func.value.id=='rclpy'and node.value.func.attr=='init':break
 prefix.append(node)
else:raise AssertionError('Exact ROS init boundary missing')
assert 'validate_physical_launch' in ast.unparse(ast.Module(body=prefix,type_ignores=[]))
sys.addaudithook(deny)
with patch.object(z,'fresh',fresh),patch.object(Path,'open',opener),patch.object(coherent,'acquire',acquire):
 exec(compile(ast.Module(body=prefix,type_ignores=[]),str(program),'exec'),{'__file__':str(program),'__name__':'offline_main_owner_prefix'})
assert calls==dict(saved_fresh=1,isolated_guard=1,isolated_acquisition=1),calls
assert not(task/'TRIAL-GUARD-INTENT.json').exists() and not(task/'TRIAL-ENTRY-ACQUISITION').exists() and not(task/'PHYSICAL-INTENT.json').exists()
print(json.dumps(dict(passed=True,execution_contract=ref(CONTRACT_PATH),owner_execution=execution_reference,worker=ref(__file__),owner=ref(program),task=ref(Path(os.environ['DM_UNLOADED_TASK_CONFIG'])),saved_fresh=ref(Q/'MAIN-PREGO-FRESH.json'),before_counted_GO=True,live_reads=0,ROS_initialized=False,physical_calls=0,hardware_admission=False,prefix_statements=len(prefix),calls=calls,actual_controller_identity_checked=True,actual_parent_physical_launch_validated=True)))
