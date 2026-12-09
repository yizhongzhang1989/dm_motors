"""Run binding validation with the same selected imports as the actual owner."""
from pathlib import Path

from unloaded_runtime_context import read, checked


def command(task_reference):
    task = read(task_reference)
    checked(task['owner_bundle'])
    owner = Path(task['owner_bundle']['path']).parent
    supervisor = Path(task['supervisor'])
    context = owner / 'unloaded_runtime_context.py'
    if not context.is_file() or not supervisor.is_dir():
        raise ValueError('Selected owner and supervisor are required')
    tools = str(Path(__file__).resolve().parent)
    roots = [str(owner), str(supervisor), tools]
    # The preparation helpers import the repository's newer profile schema.
    # Load them first, then select the immutable runtime context before any
    # owner/parent import. Their read/put helpers are independent of gain and
    # executable selection. Do not let their cached context choose a broker.
    code = (
        'import sys,json;from pathlib import Path;'
        f'sys.path.insert(0,{tools!r});'
        'from complete_unloaded_binding import validate;'
        'import check_unloaded_standalone_entry;'
        'assert "unloaded_task_context" not in sys.modules;'
        'sys.modules.pop("unloaded_runtime_context",None);'
        f'sys.path[:0]={roots!r};'
        'import unloaded_runtime_context as selected;'
        f'assert Path(selected.__file__).resolve()==Path({str(context)!r}).resolve();'
        f'print(json.dumps(validate({task_reference!r})))'
    )
    return ['/usr/bin/python3', '-B', '-c', code]
