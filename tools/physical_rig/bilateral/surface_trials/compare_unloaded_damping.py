"""Same-condition damping report using the retained matching/burden methods.

This is separate from the three passive/active lightness pairs. It reports
measured differences and the existing quantization allowance; parameter
readback alone cannot establish a physical damping effect.
"""
import argparse
import importlib.util
import json
from pathlib import Path
import unloaded_burden_capture as capture
import unloaded_burden_evidence as evidence
from score_unloaded_burden_scope import load_scoped_capture, profile
from prepare_unloaded_profile import put


def compare_loaded(reference, variant, *, expected_reference, expected_variant,
                   parameter, matching_assess):
    if parameter not in ('local_damping','coupling_damping'):
        raise ValueError('One declared damping coordinate required')
    changed={k for k in expected_reference if expected_reference[k]!=expected_variant.get(k)}
    if (set(expected_reference)!=set(expected_variant) or changed!={parameter}
            or reference['parameters']!=expected_reference or variant['parameters']!=expected_variant):
        raise ValueError('Exactly one selected damping change and actual readbacks required')
    primary=evidence.assess_pair(variant,reference,matching_assess=matching_assess)
    reverse=evidence.assess_pair(reference,variant,matching_assess=matching_assess)
    independent=(reference['capture_sha256']!=variant['capture_sha256']
                 and reference['go_monotonic']!=variant['go_monotonic'])
    qualified=independent and all(primary['eligibility'].values()) and all(w['matching_eligible'] for w in primary['windows'])
    return dict(same_condition_comparison_qualified=bool(qualified),
        parameter=parameter,settings=[expected_reference[parameter],expected_variant[parameter]],
        capture_ids=[reference['id'],variant['id']],independent=independent,
        eligibility=primary['eligibility'],preconditions=primary['preconditions'],
        variant_relative_to_reference=primary['windows'],reference_command_burden=reverse['windows'],
        following=dict(reference=reference.get('loader_audit',{}).get('following_scope'),
                       variant=variant.get('loader_audit',{}).get('following_scope')),
        lightness_pair_credit=0,contact_cycle_credit=0,calibrated_hand_force=False,
        hardware_admission=False,
        scope='Matched measured operating comparison only. Preserve all raw differences and quantization intervals; no effect inferred solely from parameter readback.')


def compare(contract, reference_spec, variant_spec, variant_name):
    if variant_name not in ('local15','coupling015') or any(s['kind']!='active' for s in (reference_spec,variant_spec)):
        raise ValueError('Two actual active captures and a frozen damping variant required')
    for key,module in (('evaluator',evidence),('profile',profile),('capture_adapter',capture)):
        if contract[key]!=capture.reference(Path(module.__file__)):
            raise ValueError('Damping comparison does not use the frozen measurement method')
    if contract['damping_comparator']!=capture.reference(Path(__file__)):
        raise ValueError('Unselected damping comparison entry')
    reference,variant=map(load_scoped_capture,(reference_spec,variant_spec))
    if (min(reference['go_monotonic'],variant['go_monotonic'])<=contract['created_monotonic']
            or contract['boot_id']!=Path('/proc/sys/kernel/random/boot_id').read_text().strip()):
        raise ValueError('Prospective same-boot comparison required')
    selected=importlib.util.spec_from_file_location('frozen_matching',capture.checked(contract['matching']))
    matching=importlib.util.module_from_spec(selected);selected.loader.exec_module(matching)
    return compare_loaded(reference,variant,
        expected_reference=capture.read(contract['parameters']['baseline']),
        expected_variant=capture.read(contract['parameters'][variant_name]),
        parameter='local_damping' if variant_name=='local15' else 'coupling_damping',matching_assess=matching.assess)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('contract','reference','variant','output'):parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--variant-name',choices=('local15','coupling015'),required=True)
    args=parser.parse_args()
    result=compare(*[json.loads(getattr(args,n).read_text()) for n in ('contract','reference','variant')],args.variant_name)
    put(args.output,result)
    print(json.dumps(dict(same_condition_comparison_qualified=result['same_condition_comparison_qualified'],lightness_pair_credit=0)))
