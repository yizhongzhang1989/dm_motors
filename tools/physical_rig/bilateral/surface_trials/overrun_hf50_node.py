"""Add the model-qualified HF50 range selector to the isolated K200 brake node.

The caller supplies immutable parent and model snapshots and records their
hashes. This does not install or launch a controller, or admit hardware motion.
"""
from pathlib import Path
import shutil

from source_priority import replace_once


def install(source, model):
    source, model = Path(source), Path(model)
    copied = [
        'src/bilateral.cpp',
        'include/dm_motor_bilateral_control/bilateral.hpp',
        'include/dm_motor_bilateral_control/slave_overrun_brake.hpp',
        'include/dm_motor_bilateral_control/overrun_range_shape.hpp',
    ]
    for relative in copied:
        target = source / relative
        target.parent.chmod(0o755)
        if target.exists():
            target.chmod(0o644)
        shutil.copy2(model / relative, target)
    edits = []

    def edit(relative, old, new):
        p = source / relative
        updated = replace_once(p.read_text(), old, new)
        p.chmod(0o644)
        p.write_text(updated)
        edits.append(dict(path=relative, old=old, new=new))

    h = 'include/dm_motor_bilateral_control/spring_response.hpp'
    edit(h, '#include "dm_motor_bilateral_control/bilateral.hpp"',
         '#include "dm_motor_bilateral_control/bilateral.hpp"\n'
         '#include "dm_motor_bilateral_control/overrun_range_shape.hpp"')
    model_text = (model / h).read_text()
    start = model_text.index('  static SpringResponse selected_overrun_range(')
    factory = model_text[start:model_text.index('\n  }', start)+4]
    edit(h, '  static SpringResponse selected_surface_range(double k) {',
         factory+'\n  static SpringResponse selected_surface_range(double k) {')

    h = 'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    edit(h, 'inline bool tunable_selected(const std::string & p) {',
         'inline bool overrun_range_selected(const std::string & p) '
         '{return p==overrun_range::profile;}\n'
         'inline bool tunable_selected(const std::string & p) {')
    edit(h, 'return p==tunable_profile || p==surface_zero_profile;',
         'return p==tunable_profile || p==surface_zero_profile || overrun_range_selected(p);')
    edit(h, '{return p==overrun_brake_profile;}',
         '{return p==overrun_brake_profile || overrun_range_selected(p);}')
    edit(h, '{return p==hf45_zero_profile || overrun_brake_selected(p);}',
         '{return p==hf45_zero_profile || p==overrun_brake_profile;}')
    edit(h, 'return p==hf75_zero_profile || p==surface_zero_profile || hf45_selected(p);',
         'return p==hf75_zero_profile || p==surface_zero_profile || '
         'hf45_selected(p) || overrun_range_selected(p);')
    edit(h, '  settings.validate();\n  if(settings.research_slave_overrun_brake',
         '  settings.validate();\n'
         '  if(settings.research_overrun_range!=overrun_range_selected(profile))\n'
         '    throw std::invalid_argument("Overrun range flag / profile mismatch");\n'
         '  if(settings.research_slave_overrun_brake')
    edit(h, 'Overrun brake flag requires its fixed profile',
         'Overrun brake flag requires its fixed or range profile')
    edit(h, 'const double ratio = profile==surface_zero_profile ?',
         'const double ratio = overrun_range_selected(profile) ? '
         'overrun_range::high(k)/k : profile==surface_zero_profile ?')

    h = 'src/bilateral_control_node.cpp'
    edit(h, '    settings_.research_slave_overrun_brake=',
         '    settings_.research_overrun_range=ordinary_k20_research::overrun_range_selected(research_profile_);\n'
         '    settings_.research_slave_overrun_brake=')
    edit(h, 'spring_response_.emplace(ordinary_k20_research::hf45_selected(research_profile_) ?',
         'spring_response_.emplace(ordinary_k20_research::overrun_range_selected(research_profile_) ? '
         'SpringResponse::selected_overrun_range(settings_.stiffness) : '
         'ordinary_k20_research::hf45_selected(research_profile_) ?')
    edit(h, 'auto spring=research_profile_==ordinary_k20_research::surface_zero_profile ?',
         'auto spring=ordinary_k20_research::overrun_range_selected(research_profile_) ?\n'
         '              SpringResponse::selected_overrun_range(candidate.stiffness) :\n'
         '              research_profile_==ordinary_k20_research::surface_zero_profile ?')
    edit(h, '(spring_response_->enabled() || research_profile_==ordinary_k20_research::surface_zero_profile)',
         '(spring_response_->enabled() || research_profile_==ordinary_k20_research::surface_zero_profile || '
         'ordinary_k20_research::overrun_range_selected(research_profile_))')
    return dict(copied=copied, edits=edits)
