"""Prospective burden scoring with actual following and loader coverage separate.

Pure saved-data entry. The original scorer and historical results are retained.
Matching, force, resolution, source and observation requirements are unchanged.
"""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import time

import numpy as np
import unloaded_burden_capture as capture
import unloaded_burden_evidence as evidence
import unloaded_burden_following as following
import unloaded_following_scope as scope
import free_burden_start_reverse26 as profile


def load_scoped_capture(spec):
    result = capture.load_capture(spec)
    if spec['kind'] == 'active':
        separated = scope.assess(spec)
        # Recompute from the audited complete recording, not a supplied boolean.
        if separated['original_score'] != capture.read(spec['following']):
            raise ValueError('Saved original following score differs from raw recomputation')
        result['evidence']['following_or_passive_stationarity'] = separated['actual_following_supported']
        result['loader_audit']['following_scope'] = separated
    return result


def score(contract, active_spec, passive_spec, *, diagnostic=False):
    modules = dict(evaluator=evidence, profile=profile, capture_adapter=capture,
                   following_adapter=following, following_scope=scope)
    for key, module in modules.items():
        if capture.reference(Path(module.__file__)) != contract[key]:
            raise ValueError('Effective contract differs from loaded '+key)
    if contract['scorer'] != capture.reference(Path(__file__)):
        raise ValueError('Effective contract differs from loaded scorer')
    created = contract['created_monotonic']
    if type(created) not in (int, float) or not math.isfinite(created) or created < 0:
        raise ValueError('Finite prospective contract creation time required')
    if contract['boot_id'] != Path('/proc/sys/kernel/random/boot_id').read_text().strip():
        raise ValueError('Prospective contract clock belongs to another boot')
    if active_spec['kind'] != 'active' or passive_spec['kind'] != 'passive':
        raise ValueError('Explicit active/passive roles required')
    active, passive = load_scoped_capture(active_spec), load_scoped_capture(passive_spec)
    prospective = min(active['go_monotonic'], passive['go_monotonic']) > created
    if not prospective and not diagnostic:
        raise ValueError('Historical captures require explicit diagnostic mode; no new credit')
    if active['parameters'] != capture.read(contract['parameters']['baseline']):
        raise ValueError('Pair does not use frozen baseline parameters')
    match_spec = importlib.util.spec_from_file_location('frozen_burden_matching', capture.checked(contract['matching']))
    matching = importlib.util.module_from_spec(match_spec)
    match_spec.loader.exec_module(matching)
    numeric = evidence.assess_pair(active, passive, matching_assess=matching.assess)
    return dict(passed=bool(numeric['passed'] and prospective and not diagnostic),
                diagnostic=diagnostic, prospective_capture_eligible=prospective,
                numerical_pair_result=numeric,
                capture_loading=dict(active=active['loader_audit'], passive=passive['loader_audit']),
                historical_credit=0, lightness_qualified=False, hardware_admission=False,
                scope='One pair only; three independent qualified pairs still required. '
                      'Source stroke and speed coverage remain separate claims.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('contract', 'active', 'passive', 'output'):
        parser.add_argument('--'+key, type=Path, required=True)
    parser.add_argument('--diagnostic', action='store_true', help='Saved-data analysis only; cannot award a qualified pair')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output already exists; preserve the original score')
    result = score(json.loads(args.contract.read_text()), json.loads(args.active.read_text()),
                   json.loads(args.passive.read_text()), diagnostic=args.diagnostic)
    result.update(at=time.monotonic(), contract=capture.reference(args.contract),
                  descriptors=dict(active=capture.reference(args.active), passive=capture.reference(args.passive)))
    def scalar(value):
        if isinstance(value, np.generic):
            return value.item()
        raise TypeError(type(value).__name__)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False, default=scalar)
        stream.write('\n')
    print(json.dumps(dict(passed=result['passed'], diagnostic=result['diagnostic'], output=str(args.output))))
    return 0 if result['passed'] or args.diagnostic else 2


if __name__ == '__main__':
    raise SystemExit(main())
