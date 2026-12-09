"""Prepare one isolated source candidate, without compiling or launching it."""
from pathlib import Path
import shutil
from build_unloaded_runtime import reference
from prepare_unloaded_profile import put


def replace_one(text, old, new):
    if text.count(old) != 1:
        raise ValueError('Expected one retained source binding: '+old[:90])
    return text.replace(old, new)


def prepare(original, output):
    original, output = Path(original), Path(output)
    if output.exists():
        raise ValueError('New source candidate required')
    output.mkdir()
    for name in ('source', 'common'):
        shutil.copytree(original/name, output/name)
    source = output/'source'
    root = Path(__file__).parent
    names = ('bounded_unloaded_return.hpp', 'bounded_unloaded_return_plan.hpp',
             'test_bounded_unloaded_return.cpp', 'replay_bounded_unloaded_return.cpp')
    for name in names:
        shutil.copyfile(root/name, source/name)
    p = source/'plan_stream.cpp'
    text = p.read_text().replace('bounded_unloaded_reference', 'bounded_unloaded_return')
    text = replace_one(text, '#include "bounded_unloaded_return.hpp"', '#include "bounded_unloaded_return_plan.hpp"')
    text = replace_one(text, '--bounded-unloaded-reference', '--bounded-unloaded-return')
    text = replace_one(text, 'target.kp!=bounded::kp || ', '')
    text = replace_one(text, 'exact P246 D2457 V0 FF0 request', 'declared P schedule and exact D2457 V0 FF0 request')
    text = replace_one(text, 'pending?std::nextafter(.006,0.):guard_age);',
                       'pending?std::nextafter(.006,0.):guard_age,target.kp);')
    text = replace_one(text, '    const auto plan = rig_plan::parse(input);',
        '    const auto plan = rig_plan::parse(input);\n'
        '    if(config.bounded_unloaded_return) surface_research::bounded_unloaded_return::validate_plan(plan);')
    text = replace_one(text, '      << "\\\",\\\"bounded_reference_header_sha256\\\":\\\"" << BOUNDED_REFERENCE_SHA256',
        '      << "\\\",\\\"bounded_return_header_sha256\\\":\\\"" << BOUNDED_REFERENCE_SHA256\n'
        '      << "\\\",\\\"bounded_return_plan_sha256\\\":\\\"" << BOUNDED_RETURN_PLAN_SHA256')
    p.write_text(text)
    p = source/'CMakeLists.txt'
    text = p.read_text().replace('file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/bounded_unloaded_reference.hpp" BOUNDED_REFERENCE_SHA256)',
        'file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/bounded_unloaded_return.hpp" BOUNDED_REFERENCE_SHA256)\n'
        'file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/bounded_unloaded_return_plan.hpp" BOUNDED_RETURN_PLAN_SHA256)')
    text = text.replace('CMAKE_CONFIGURE_DEPENDS bounded_unloaded_reference.hpp',
                         'CMAKE_CONFIGURE_DEPENDS bounded_unloaded_return.hpp bounded_unloaded_return_plan.hpp')
    text = replace_one(text, 'BOUNDED_REFERENCE_SHA256="${BOUNDED_REFERENCE_SHA256}")',
        'BOUNDED_REFERENCE_SHA256="${BOUNDED_REFERENCE_SHA256}" BOUNDED_RETURN_PLAN_SHA256="${BOUNDED_RETURN_PLAN_SHA256}")')
    for name in ('test_bounded_unloaded_return', 'replay_bounded_unloaded_return'):
        text += '\nadd_executable('+name+' '+name+'.cpp)\n'
        text += 'target_compile_features('+name+' PRIVATE cxx_std_17)\n'
        text += 'target_compile_options('+name+' PRIVATE -Wall -Wextra -Werror -UNDEBUG)\n'
        text += 'target_compile_definitions('+name+' PRIVATE BOUNDED_REFERENCE_GUARD_HEADER="static_loading_guard.hpp")\n'
    text += 'add_test(NAME bounded_unloaded_return COMMAND test_bounded_unloaded_return)\n'
    p.write_text(text)
    return put(output/'PREPARED.json', dict(passed=True, builder=reference(__file__),
        selected_source=reference(source/'plan_stream.cpp'), original_source=reference(original/'source/plan_stream.cpp'),
        files=[reference(source/n) for n in (*names, 'CMakeLists.txt', 'static_loading_guard.hpp')],
        hardware_admission=False, build_started=False))
