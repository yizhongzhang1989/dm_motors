"""Score one audited active/passive pair; never enables or controls hardware."""
import argparse
import importlib.util
import json
from pathlib import Path
import time
import numpy as np
import unloaded_burden_capture as capture
import unloaded_burden_evidence as evidence
import free_burden_start_reverse26 as profile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--contract', required=True, type=Path)
    parser.add_argument('--active', required=True, type=Path)
    parser.add_argument('--passive', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output already exists; preserve the original score')
    contract = json.loads(args.contract.read_text())
    for key, module in [('evaluator', evidence), ('profile', profile)]:
        if capture.reference(Path(module.__file__)) != contract[key]:
            raise ValueError('Effective contract differs from loaded '+key)
    match_path = capture.checked(contract['matching'])
    spec = importlib.util.spec_from_file_location('frozen_burden_matching', match_path)
    matching = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(matching)
    active_spec = json.loads(args.active.read_text())
    passive_spec = json.loads(args.passive.read_text())
    if active_spec['kind'] != 'active' or passive_spec['kind'] != 'passive':
        raise ValueError('Explicit active/passive capture roles required')
    active, passive = capture.load_capture(active_spec), capture.load_capture(passive_spec)
    if active['parameters'] != capture.read(contract['parameters']['baseline']):
        raise ValueError('Pair does not use frozen baseline parameters')
    result = evidence.assess_pair(active, passive, matching_assess=matching.assess)
    result.update(at=time.monotonic(), contract=capture.reference(args.contract),
                  descriptors=dict(active=capture.reference(args.active), passive=capture.reference(args.passive)),
                  loader=capture.reference(Path(capture.__file__)), scorer=capture.reference(Path(__file__)),
                  capture_loading=dict(active=active['loader_audit'], passive=passive['loader_audit']))
    def scalar(value):
        if isinstance(value, np.generic):
            return value.item()
        raise TypeError(type(value).__name__)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False, default=scalar)
        stream.write('\n')
    print(json.dumps(dict(passed=result['passed'], lightness_qualified=False, output=str(args.output))))
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
