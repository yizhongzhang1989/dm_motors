"""Verify the original outer STOP/reconstruction boundary with diagnostic-only additions."""
import ast
import copy
from pathlib import Path


def boundary(path):
    matches = [node for node in ast.walk(ast.parse(Path(path).read_text()))
               if isinstance(node, ast.Try) and any(
                   any(isinstance(value, ast.keyword) and value.arg == 'independent_restoration_required'
                       for value in ast.walk(handler)) for handler in node.handlers)]
    if len(matches) != 1:
        raise ValueError('Exactly one original STOP/restoration boundary required')
    return matches[0]


def check(path, original):
    candidate = copy.deepcopy(boundary(path))
    extra = dict(broker_stop_sent_ns="locals().get('stop_ns')",
                 failure_observed_ns='time.monotonic_ns()',
                 latest_raw='{str(a):v for a,v in raw_latest.items()}')
    seen = set()
    for node in ast.walk(candidate):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                and node.func.id == 'dict'
                and any(k.arg == 'independent_restoration_required' for k in node.keywords)):
            for key in node.keywords:
                if key.arg in extra:
                    if key.arg in seen or ast.dump(key.value) != ast.dump(ast.parse(extra[key.arg], mode='eval').body):
                        raise ValueError('Unexpected diagnostic expression')
                    seen.add(key.arg)
            node.keywords = [key for key in node.keywords if key.arg not in extra]
    if seen != set(extra) or ast.dump(candidate) != ast.dump(boundary(original)):
        raise ValueError('Original STOP or reconstruction behavior changed')
    return dict(passed=True, diagnostic_fields=sorted(seen),
                original_stop_and_reconstruction_boundary_unchanged=True,
                runner_executed=False, hardware_admission=False)
