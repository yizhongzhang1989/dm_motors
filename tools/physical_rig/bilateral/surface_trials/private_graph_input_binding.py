"""Check the files and arguments consumed by the seven private graph children.

Read-only and independent of ROS. In particular, a valid WORLD.json reference
does not prove that world_bridge receives the same digest in argv.
"""
import hashlib
from pathlib import Path


def checked(reference):
    if (set(reference) != {'path', 'sha256'}
            or not Path(reference['path']).is_absolute()
            or hashlib.sha256(Path(reference['path']).read_bytes()).hexdigest()
            != reference['sha256']):
        raise ValueError('Private graph input reference differs')


def check(graph):
    commands = graph['commands']
    roles = [item['name'] for item in commands]
    if (graph.get('hardware_admission') is not False or len(roles) != 7
            or set(roles) != {'broker', 'world', 'A', 'B', 'C', 'controller', 'legacy'}):
        raise ValueError('Exactly seven declared private children required')
    for reference in (graph['source_refs'] + graph['parameter_files']
                      + [graph['world'], graph['environment']]):
        checked(reference)
    parameters = [reference['path'] for reference in graph['parameter_files']]
    if len(parameters) != 6 or len(set(parameters)) != 6:
        raise ValueError('Exactly six distinct parameter files required')
    consumed = []
    for item in commands:
        checked(item['executable'])
        args = item['args']
        if not args or args[0] != item['executable']['path']:
            raise ValueError('Child executable differs from argv')
        if item['name'] == 'world':
            if args[1:] != [graph['world']['path'], graph['world']['sha256']]:
                raise ValueError('World argv path/digest differs from checked configuration')
        else:
            if len(args) < 3 or args.count('--params-file') != 1 or args[-2] != '--params-file':
                raise ValueError('One final parameter file argument required')
            consumed.append(args[-1])
    if sorted(consumed) != sorted(parameters):
        raise ValueError('Consumed parameter files differ from checked references')
    return dict(passed=True, children_checked=7, parameter_files_checked=6,
                world_arguments_checked=True, hardware_admission=False)
