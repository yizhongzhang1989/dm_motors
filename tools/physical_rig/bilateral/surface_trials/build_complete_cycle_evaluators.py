"""Freeze complete-cycle scoring kernels with current task bindings; no I/O."""
import ast
from pathlib import Path
import shutil

from build_unloaded_runtime import reference, functions
from prepare_unloaded_profile import put
from unloaded_runtime_context import read, checked, COMPLETE_K200_ID, COMPLETE_K200_CAUSAL_ID, COMPLETE_K200_CAUSAL_SOURCE_SHA, COMPLETE_K200_IDS, PROTOCOLS, COMPLETE_K200_CAUSAL_IDS, COMPLETE_K200_BOUNDED_ID, COMPLETE_K200_SOURCES, BOUNDED_CONTACT_IDS, COMPLETE_FIXED_HOLD_ID
from build_direct_loaded_evaluators import once
from build_bounded_unloaded_evaluators import freeze_dependencies
from direct_loaded_evaluation import validate_native_alignment_policy
from selected_controller_replay import validate as validate_replay
from unloaded_runtime_context import PROGRAM_HASHES


def build(output, workspace, alignment, *, profile_id=COMPLETE_K200_ID, runtime_build=None,
          controller_sha=None, replay_consumer=None):
    if profile_id not in COMPLETE_K200_IDS:
        raise ValueError('Explicit complete-cycle evaluator profile required')
    output, workspace = Path(output), Path(workspace)
    output.mkdir()
    tools = Path(__file__).parent
    controller_sha = controller_sha or PROGRAM_HASHES['controller']
    replay_consumer = replay_consumer or reference(workspace/'session1587-positive-P82-interval-cycle001/ACTUAL-REPLAY-CONSUMER001.json')
    validate_replay(controller_sha, replay_consumer)
    old = workspace/'session1587-positive-P82-interval-cycle001'
    loaded = workspace/'session1613-positive-K200-held001/scoring002/evaluators'
    policy = validate_native_alignment_policy(alignment)
    if policy['version'] != 'native_received_code_bracket_witness_v1':
        raise ValueError('Selected current native alignment required')
    inputs, comparisons, evaluators = [], [], {}
    # Preserve the exact historical helper versions actually used by AB771.
    helpers = [old/n for n in ('held_assessment_variable_d.py', 'window_load_variable_d.py',
                               'nearface_approach.py', 'saved_positive_moving_release.py')]
    helpers += [old/'python-candidate'/n for n in (
        'saved_causal_c_motion.py', 'causal_release_excitation_scope.py', 'absolute_performance_caps.py',
        'causal_endpoint_evidence.py', 'causal_input_release.py', 'fixed_endpoint_evidence_original.py')]
    helpers += [workspace/'session1110-stiffness-contact001/held_assessment.py']
    helpers += [workspace/'session1025-quiescent-release-review001/held_port_observation.py',
                workspace/'session1020-measurement-review001/window_load_evidence.py']
    for p in helpers:
        shutil.copyfile(p, output/p.name)
        inputs.append(reference(p))
    if profile_id in COMPLETE_K200_CAUSAL_IDS:
        p = output/'causal_input_release.py'
        text = p.read_text()
        protocol, face = PROTOCOLS[profile_id]
        text = once(text, 'causal_positive_p82_load60_active_current26_v1', protocol)
        text = once(text, 'positive_p82_load60_active_current26', face)
        p.write_text(text)
        # The saved-event branch is reached only for a live moving release.
        # It must check the selected protocol, just like the live detector.
        p = output/'saved_positive_moving_release.py'
        p.write_text(once(p.read_text(), 'causal_positive_p82_load60_active_current26_v1', protocol))
    for name in ('complete_cycle_evaluation.py', 'direct_loaded_evaluation.py', 'unloaded_runtime_context.py'):
        shutil.copyfile(tools/name, output/name)
        inputs.append(reference(tools/name))
    if profile_id in COMPLETE_K200_CAUSAL_IDS:
        selected_runtime = read(runtime_build)
        checked(selected_runtime['source_profile'])
        if selected_runtime['source_profile']['sha256'] != COMPLETE_K200_SOURCES[profile_id]:
            raise ValueError('Selected causal runtime required for observer dependency')
        observer = Path(runtime_build['path']).parent/'active/supervisor/withdrawal_evidence_roles.py'
        shutil.copyfile(observer, output/observer.name)
        inputs.extend([runtime_build, reference(observer)])
    closure = put(output/'HELPER-CLOSURE.json', dict(files=[reference(output/p.name) for p in helpers],
        originals=[reference(p) for p in helpers], hardware_admission=False))
    roles = [('raw', loaded/'raw.py', "'Offline original-sample audit"),
             ('replay', loaded/'replay.py', 'from pathlib import Path\nimport bisect, csv'),
             ('held', old/'AB771/held771.py', 'from pathlib import Path\nimport json, sys, time, hashlib, csv, subprocess'),
             ('motion', old/'AB771/motion771.py', 'from pathlib import Path\nimport json, sys, time, hashlib\n'),
             ('following_release', old/'AB771/primary771.py', 'import numpy as np'),
             ('approach', old/'AB771/approach771.py', 'from pathlib import Path\nimport hashlib, json, sys, time')]
    for role, path, marker in roles:
        original = path.read_text()
        body = original[original.index(marker):]
        numeric = functions(body)
        for oldname, newname in [('ACTUAL771-PHYSICAL-REVIEW001.json', 'PHYSICAL-REVIEW.json'),
            ('AB771-samples.npz', 'samples.npz'), ('ACTUAL771-HELD001.json', 'HELD.json'),
            ('ACTUAL771-PRIMARY-PERFORMANCE001.json', 'PRIMARY-PERFORMANCE.json'),
            ('ACTUAL771-APPROACH001.json', 'APPROACH.json'), ('ACTUAL771-MOTION001.json', 'MOTION.json'),
            ('ACTUAL771-APPLIED-MOTION001.json', 'APPLIED-MOTION.json'), ('replay771', 'replay')]:
            body = body.replace(oldname, newname)
        body = body.replace("str(D / 'supervisor')", "str(_CURRENT['supervisor'])")
        body = body.replace("str(Q / 'python-candidate')", "str(T)")
        body = body.replace("str(Q.parent)", "str(T)").replace("str(A.parent)", "str(T)")
        body = body.replace("A.parent / 'saved_positive_moving_release.py'", "T / 'saved_positive_moving_release.py'")
        body = body.replace("Q / 'python-candidate/saved_causal_c_motion.py'", "T / 'saved_causal_c_motion.py'")
        body = body.replace("Q / 'python-candidate/causal_release_excitation_scope.py'", "T / 'causal_release_excitation_scope.py'")
        body = body.replace("Q/'python-candidate/absolute_performance_caps.py'", "T/'absolute_performance_caps.py'")
        body = body.replace("Q / 'NEARFACE-APPROACH-CONTRACT001.json'", "_CURRENT['approach_contract']")
        body = body.replace("Q / 'RETAINED-FREE-WINDOW-SCOPE001.json'", "_CURRENT['free_contract']")
        body = body.replace("Q/'RETAINED-FREE-WINDOW-SCOPE001.json'", "_CURRENT['free_contract']")
        body = body.replace("Q / 'FULL-CONTEXT-FIXTURE001.json'", "_CURRENT['full_context_fixture']")
        body = body.replace("contract['only_trial'] == 'AB771'", "contract['only_trial'] == _CURRENT['trial']")
        if role == 'replay':
            body = once(body, "sys.path[:0] = [str(W), str(N), '/home/robot/Documents/dm_motors/tools/physical_rig/bilateral/surface_trials']",
                        "sys.path[:0] = [str(_CURRENT['supervisor']), str(T)]")
            body = once(body, "binary = W / 'session1533-C61cap088-negative-K1000-cycle001/check_actual_gains'",
                        "binary = Path(_CURRENT['replay_consumer_data']['binary']['path'])")
            body = once(body, "consumer=read(W/'session1587-positive-P82-interval-cycle001/ACTUAL-REPLAY-CONSUMER001.json')",
                        "consumer=_CURRENT['replay_consumer_data']")
            body = once(body, "reused_from=ref(W/'session1587-positive-P82-interval-cycle001/ACTUAL-REPLAY-CONSUMER001.json')",
                        "reused_from=_CURRENT['controller_replay']")
        if role == 'raw' and profile_id in BOUNDED_CONTACT_IDS:
            body = once(body, 'ALLOWED_D = {PROFILE.D_CODE}',
                'ALLOWED_D = {PROFILE.D_CODE}\nALLOWED_P = {PROFILE.gain_code(i)*500/4095 for i in range(13001)}')
            body = once(body, 'assert kp == PROFILE.P_CODE * 500 / 4095 and round(kd * 4095 / 5) in ALLOWED_D',
                'assert kp in ALLOWED_P and round(kd * 4095 / 5) in ALLOWED_D')
            marker = "plan = list(csv.DictReader(Path(sel['plan']['path']).open()))"
            source_auditor = 'audit_fixed_contact_hold' if profile_id == COMPLETE_FIXED_HOLD_ID else 'audit_bounded_k200_contact'
            body = once(body, marker,
                "from "+source_auditor+" import verify as verify_projection\n"
                "projection=verify_projection(sel['plan'],ref(O/'commands.jsonl'),ref(O/'producer-summary.json'),_CURRENT['source_bundle'],_CURRENT['trial_directory']/'SOURCE-PROJECTION',clearance=_CURRENT['source_clearance'])\n"+marker)
            body = once(body, "assert all((row[k] == float(wanted[k]) for k in ('position', 'velocity', 'kp', 'kd', 'torque')))",
                "assert row['declared_position'] == float(wanted['position']) and all((row[k] == float(wanted[k]) for k in ('velocity', 'kp', 'kd', 'torque')))")
            body = once(body, 'source_guard_verified=guard_count,',
                        'source_projection=projection, source_guard_verified=guard_count,')
        if role == 'held':
            body = once(body, "read(W / 'session1587ab-ACTUAL-AB771-INTENT.json')", "read(_CURRENT['physical_intent'])")
            body = once(body, "str(W / 'session1110-stiffness-contact001'), str(W / 'session1025-quiescent-release-review001'), str(W / 'session1020-measurement-review001'), str(T)", "str(T)")
        if role == 'motion':
            body = once(body, "T = R / 'tools/physical_rig/bilateral/surface_trials'", "T = _CURRENT['tools']")
        if role == 'following_release':
            body = once(body, 'releases = {}',
                        "from native_bracket_release_alignment import align as align_native\n"
                        "alignment_policy=read(_CURRENT['native_alignment']['path'])\n"
                        "assert require_predeclared([(_CURRENT['native_alignment'],alignment_policy)],read(D/'ROOT-ADMISSION001.json'),src['started'])\n"
                        "releases = {}; native_alignment_audits = {}")
            body = once(body, '        scores[kind] = release(grid - origin, pos,',
                        "        if kind == 'native':grid,pos,native_alignment_audits[name]=align_native(data,origin,end)\n"
                        '        scores[kind] = release(grid - origin, pos,')
            body = once(body, 'release=releases, endpoint_brackets=brackets,',
                        "release=releases, endpoint_brackets=brackets, native_alignment=_CURRENT['native_alignment'], native_alignment_audits=native_alignment_audits,")
            body = body.replace("trial=_CURRENT['trial'], source=ref(__file__), scope='Retained near-face input, original predeclared v10/v7 kernels and fixed21..25.5window. Contact/nearface loading independently scored. Selected representative motion evidence is combined separately; lightness and full usability are not inferred.'",
                        "trial=_CURRENT['trial'], source=ref(__file__), scope='Complete K200 cycle; original v10/v7 kernels and complete21..25.5window, selected native observation method, independent contact and moving input eligibility. No lightness or full usability inference.'")
        if role == 'approach':
            body = once(body, "band_entry = [r for r in fb", "score['checks']['resolved_free_start'] = bool(free)\nscore['passed'] = all(score['checks'].values())\nband_entry = [r for r in fb")
            body = once(body, 'approach_from_resolved_free_space_qualified=False', 'approach_from_resolved_free_space_qualified=score[\'passed\']')
        if numeric != functions(body):
            raise ValueError('Numeric function changed: '+role)
        header = 'from pathlib import Path\nimport sys,json,time,hashlib,subprocess\n'
        header += 'from complete_cycle_evaluation import load,read,ref,put\n_CURRENT=load('+repr(role)+',__file__)\n'
        header += '\n'.join(n+'=_CURRENT['+repr(k)+']' for n,k in (
            ('W','workspace'),('N','root'),('R','repository'),('T','tools'),('D','task'),('Q','phase'),('A','trial_directory')))+'\n'
        header += "sys.path[:0]=[str(T),str(_CURRENT['supervisor'])]\n"
        target = output/(role+'.py')
        target.write_text(header+body)
        ast.parse(target.read_text())
        evaluators[role] = reference(target)
        inputs.append(reference(path))
        comparisons.append(dict(role=role, numeric_function_bodies_unchanged=True,
            native_alignment_selected=role=='following_release', resolved_free_start_required=role=='approach'))
    freeze_dependencies(output, tools, inputs)
    for p in output.glob('*.py'):
        ast.parse(p.read_text())
    return put(output/'BUILD.json',dict(passed=True,builder=reference(__file__),inputs=inputs,profile_id=profile_id,runtime_build=runtime_build,
        controller_sha=controller_sha,controller_replay=replay_consumer,
        evaluators=evaluators,files=[reference(p)for p in sorted(output.iterdir())if p.suffix in('.py','.json')],
        helper_closure=closure,full_context_fixture=reference(old/'FULL-CONTEXT-FIXTURE001.json'),
        native_alignment=alignment,comparisons=comparisons,hardware_admission=False,full_entry_qualified=False))
