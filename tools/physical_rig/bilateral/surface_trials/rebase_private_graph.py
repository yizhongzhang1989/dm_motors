"""Copy a frozen private graph to a fresh case without launching any child."""
import ast
import hashlib
import json
from pathlib import Path
import re
import shutil
import time

from private_graph_input_binding import check, checked


def reference(path):
    return dict(path=str(path), sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest())


def prepare(previous, destination, *, ordinal, phase_id, phase_root, parent_calls):
    previous, destination, phase_root = map(Path, (previous, destination, phase_root))
    original = previous.parent
    old_case = previous.name.removesuffix('-CONFIG.json')
    case = f'case{ordinal}'
    graph = json.loads(previous.read_text())
    for ref in (graph['source_refs'] + graph['parameter_files']
                + [graph['world'], graph['environment']]):
        checked(ref)
    for command in graph['commands']:
        checked(command['executable'])
    destination.mkdir(parents=True, exist_ok=False)

    def adapt(text):
        return text.replace(str(original), str(destination)).replace(old_case, case)

    for path in original.glob('*.py'):
        text = adapt(path.read_text())
        if path.name == 'sequential_admission.py':
            text, count = re.subn(r'^Q=Path\([^\n]+\)$',
                                 lambda _: f'Q=Path({str(phase_root)!r})', text, flags=re.M)
            if count != 1:
                raise ValueError('Unrecognized sequential admission root')
        if path.name == 'workflow_case.py':
            text = re.sub(r'WORKFLOW-START\d+', f'WORKFLOW-START{ordinal}', text)
            text = re.sub(r'finite_candidate=\d+', f'finite_candidate={phase_id}', text)
            text = re.sub(r'prior_full_parent_calls=\d+', f'prior_full_parent_calls={parent_calls}', text)
        if path.name == 'private_prepare.py':
            text = re.sub(r"(session|source)='private\d+_", lambda m: f"{m[1]}='private{phase_id}_", text)
        if path.name == 'run_case.py' and 'verify_graph_inputs(c)' not in text:
            marker = '\nsys.path.insert(0,c[\'supervisor_directory\'])'
            if text.count(marker) != 1:
                raise ValueError('Unrecognized graph pre-import boundary')
            text = text.replace(marker, '\nfrom private_graph_input_binding import check as verify_graph_inputs\nverify_graph_inputs(c)\n' + marker)
        ast.parse(text)
        (destination / path.name).write_text(text)
    helper = Path(__file__).with_name('private_graph_input_binding.py')
    shutil.copyfile(helper, destination / helper.name)
    shutil.copytree(original / 'template', destination / 'template')
    inputs = list(original.glob('*.yaml')) + [original / name for name in
        ('WORLD.json', 'environment.json', 'EXPECTED-CURRENT-LIBRARIES.json')]
    for path in inputs:
        (destination / path.name).write_text(adapt(path.read_text()))

    def refresh(value):
        if isinstance(value, dict):
            if set(value) == {'path', 'sha256'} and Path(value['path']).is_relative_to(destination):
                return reference(value['path'])
            return {key: refresh(item) for key, item in value.items()}
        if isinstance(value, list):
            return [refresh(item) for item in value]
        return value

    graph = refresh(json.loads(adapt(json.dumps(graph))))
    world = next(command for command in graph['commands'] if command['name'] == 'world')
    # The digest is a positional argument, so refreshing reference objects alone
    # is insufficient. Construct the entire command from the final reference.
    world['args'] = [world['executable']['path'], graph['world']['path'], graph['world']['sha256']]
    graph['created'] = time.monotonic()
    refs = graph['source_refs'] + [reference(destination / helper.name)]
    refs += [reference(path) for path in sorted((destination / 'template').glob('*.json'))]
    graph['source_refs'] = list({ref['path']: ref for ref in refs}.values())
    check(graph)
    config = destination / f'{case}-CONFIG.json'
    config.write_text(json.dumps(graph, indent=2) + '\n')
    return reference(config)
