"""Derive one isolated D1638 contact fixture from the bounded D2457 source.

No hardware, compilation, parameter change or mutation of the original.
Inverse source comparison makes the retained publication/STOP paths explicit.
"""
from pathlib import Path
import shutil
from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from build_bounded_unloaded_return_source import replace_one

OLD = 'bounded_unloaded_return'
NEW = 'bounded_k200_contact'


def prepare(original, output):
    original, output = Path(original), Path(output)
    if output.exists():
        raise ValueError('New source candidate directory required')
    output.mkdir()
    for name in ('source', 'common'):
        shutil.copytree(original/name, output/name)
    source = output/'source'
    names = [OLD+'.hpp', OLD+'_plan.hpp', 'test_'+OLD+'.cpp', 'replay_'+OLD+'.cpp']
    differences = []
    for name in names+['plan_stream.cpp', 'CMakeLists.txt']:
        before = original/'source'/name
        text = before.read_text()
        text = text.replace(OLD, NEW).replace('bounded-unloaded-return', 'bounded-k200-contact')
        text = text.replace('D2457', 'D1638')
        if name == OLD+'.hpp':
            text = replace_one(text, '(2457.5 * 5.)', '(1638.5 * 5.)')
        inverse = text.replace(NEW, OLD).replace('bounded-k200-contact', 'bounded-unloaded-return')
        inverse = inverse.replace('D1638', 'D2457')
        if name == OLD+'.hpp':
            inverse = inverse.replace('(1638.5 * 5.)', '(2457.5 * 5.)')
        if inverse != before.read_text():
            raise ValueError('Change exceeds name and exact source damping selection')
        dest = source/name.replace(OLD, NEW)
        dest.write_text(text)
        if name in names:
            (source/name).unlink()
        differences.append(dict(before=ref(before), after=ref(dest), inverse_equal=True))
    # The production parser is exercised without ROS initialization or I/O.
    path = source/'test_physical_source_scope.cpp'
    text = path.read_text()
    extra = '''
 args=base;args.insert(args.end(),{"--physical-fixed-c-endpoint","1","--bounded-k200-contact","1"});p=parse(args);require(p.bounded_k200_contact && p.fixed_c_endpoint);
 bad=base;bad.insert(bad.end(),{"--bounded-k200-contact","1"});reject([&]{parse(bad);});
 bad=args;bad.insert(bad.end(),{"--bounded-unloaded-return","1"});reject([&]{parse(bad);});
'''
    text = replace_one(text, ' rig_plan::Target target{};', extra+' rig_plan::Target target{};')
    path.write_text(text)
    differences.append(dict(before=ref(original/'source'/path.name), after=ref(path),
                            scope='Additional actual production-parser checks; no runtime change'))
    # Explicitly reject the historical D2457 input in the new plan validator.
    path = source/('test_'+NEW+'.cpp')
    text = path.read_text()
    text = replace_one(text, '  reject([&]{b::gain_code(13001);});',
        '  bad=plan;bad.axes[3][5000].target.kd=2457.5*5./4095.;reject([&]{b::validate_plan(bad);});\n'
        '  reject([&]{b::gain_code(13001);});')
    path.write_text(text)
    differences[2]['after'] = ref(path)
    differences[2]['additional_negative_check'] = 'Reject exact historical D2457 input'
    retained = []
    for name in ('static_loading_guard.hpp', 'static_raw_feedback.hpp',
                 'static_feedback_retry.hpp', 'plan.hpp', 'moving_unloaded_stream_gate.hpp'):
        if (source/name).read_bytes() != (original/'source'/name).read_bytes():
            raise ValueError('Retained guard or endpoint dependency changed')
        retained.append(ref(source/name))
    return put(output/'PREPARED.json', dict(passed=True, builder=ref(__file__),
        differences=differences, retained=retained, old_damping_code=2457,
        selected_damping_code=1638, projection_algorithm_unchanged=True,
        production_source_inverse_equal=True, build_started=False,
        hardware_admission=False))
