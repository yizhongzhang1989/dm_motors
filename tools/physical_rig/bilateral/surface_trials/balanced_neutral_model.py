"""Install one explicit model-only normal C neutral quantization sequence."""
from pathlib import Path
import shutil
from source_priority import replace_once


def install(source):
    source = Path(source)
    rig = source / 'probe/three_motor_rig'
    shutil.copy2(Path(__file__).with_name('balanced_neutral_frame.hpp'), rig / 'balanced_neutral_frame.hpp')
    p = rig / 'fixture.cpp'
    s = p.read_text()
    s = '#include "balanced_neutral_frame.hpp"\n' + s
    s = replace_once(s, '    bool early_c_fd = false;', '''    bool balanced_c_neutral = false;
    if (c["balanced_c_neutral"]) {
      const auto option = c["balanced_c_neutral"];
      if (!option.IsScalar() || (option.Scalar() != "true" && option.Scalar() != "false"))
        throw std::invalid_argument("balanced_c_neutral requires literal true/false");
      balanced_c_neutral = option.Scalar() == "true";
    }
    bool early_c_fd = false;''')
    s = replace_once(s, '    const bool c_disabled = ab_only || ac_linked;', '''    const bool c_disabled = ab_only || ac_linked;
    if (balanced_c_neutral && (!native_c_mode || !ordinary_c26.enabled || early_c_fd))
      throw std::invalid_argument("Balanced C neutral requires ordinary C26 and original FD timing");''')
    s = replace_once(s, '    auto c_mit = [&](Tick k,', '    uint64_t balanced_neutral_count = 0;\n    auto c_mit = [&](Tick k,')
    s = replace_once(s, '      c_last_mit_requested = k;\n      commands.push_back', '''      c_last_mit_requested = k;
      auto emitted = frame;
      if (balanced_c_neutral && stage == PendingCommand::CStage::SourceNeutral &&
        probe_stop_at < 0 && probe_violation_at < 0) {
        emitted = surface_research::balanced_neutral_frame(frame, balanced_neutral_count++);
      }
      commands.push_back''')
    s = replace_once(s, '{sampled[0], sampled[1]}, frame, 0., 0., PendingCommand::Kind::Mit, stage});',
                    '{sampled[0], sampled[1]}, emitted, 0., 0., PendingCommand::Kind::Mit, stage});')
    s = replace_once(s, '        summary << ",\\n  \\\"c_fd_on_neutral_observation\\\": " << early_c_fd;',
                    '        summary << ",\\n  \\\"balanced_c_neutral\\\": " << balanced_c_neutral;\n'
                    '        summary << ",\\n  \\\"c_fd_on_neutral_observation\\\": " << early_c_fd;')
    p.chmod(0o644)
    p.write_text(s)
    p = rig / 'ordinary_k20_cp82d32_26_profile.hpp'
    s = replace_once(p.read_text(), '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);', '''  if (c["balanced_c_neutral"]) {
    const auto option = c["balanced_c_neutral"];
    require(range && option.IsScalar() &&
      (option.Scalar()=="true" || option.Scalar()=="false"),
      "Balanced C neutral requires literal true/false on the HF50 research range");
  }
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);''')
    s = replace_once(s, 'restored.remove("c_fd_on_neutral_observation");',
                    'restored.remove("c_fd_on_neutral_observation"); restored.remove("balanced_c_neutral");')
    p.chmod(0o644)
    p.write_text(s)
