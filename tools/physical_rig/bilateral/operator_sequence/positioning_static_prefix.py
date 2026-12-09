"""Actual selected static-reader prefix with saved feedback and no I/O."""
import ast,copy,importlib,json,os,sys
from pathlib import Path
from unittest.mock import patch
c=json.loads(Path(os.environ['DM_UNLOADED_ENTRY_CONFIG']).read_text())
owner=Path(c['owner_bundle']['path']).parent
sys.path[:0]=[str(owner),c['supervisor'],str(Path(c['current_wrapper']['path']).parent)]
def deny(event,args):
    if event.startswith(('socket.','subprocess.')) or event in ('os.system','os.fork','os.posix_spawn'):
        raise RuntimeError('Static prefix prohibits network/process I/O')
    if event=='open':
        if isinstance(args[0],(str,bytes))and os.fsdecode(args[0]).startswith('/dev/'):
            raise RuntimeError('Static prefix prohibits devices')
        if args[2]&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND):
            raise RuntimeError('Static prefix prohibits writes')
sys.addaudithook(deny)
import unloaded_entry_owner as m
assert Path(m.__file__).resolve()==owner/'unloaded_entry_owner.py'
saved=m.read(m.read(c['runtime_profile'])['provenance']['fresh'])
observer=importlib.import_module(Path(c['current_wrapper']['path']).stem)
program=Path(m.__file__);tree=ast.parse(program.read_text())
main=next(n for n in tree.body if isinstance(n,ast.FunctionDef)and n.name=='run');prefix=[]
for node in main.body:
    if isinstance(node,ast.Import)and any(x.name=='rclpy'for x in node.names):break
    prefix.append(node)
else:raise ValueError('Selected reader has no known pre-ROS boundary')
assert len(prefix)>15
main.name='saved_prefix';main.body=prefix;calls=[]
def fresh():calls.append(1);return copy.deepcopy(saved)
with patch.object(observer,'fresh',fresh):
    exec(compile(ast.fix_missing_locations(ast.Module(body=[main],type_ignores=[])),str(program),'exec'),m.__dict__)
    m.saved_prefix()
assert calls==[1]
print(json.dumps(dict(passed=True,prefix_statements=len(prefix),ROS_initialized=False,live_reads=0,hardware_admission=False)))
