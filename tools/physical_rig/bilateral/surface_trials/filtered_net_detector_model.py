"""Install one fixed detector experiment into a copy of the frozen NET fixture.

BASE and existing NET arithmetic stay unchanged when the new selector is false.
No ROS deployment. The parent must already contain the original NET branch.
"""
from pathlib import Path
import shutil


def install(source):
    source = Path(source)

    def patch(name, replacements):
        path = source / name
        text = path.read_text()
        for before, after in replacements:
            assert text.count(before) == 1, (name, before)
            text = text.replace(before, after)
        path.chmod(0o644)
        path.write_text(text)

    patch('include/dm_motor_bilateral_control/spring_response.hpp', [
        ('#include "dm_motor_bilateral_control/net_unloading_memory.hpp"',
         '#include "dm_motor_bilateral_control/net_unloading_memory.hpp"\n'
         '#include "dm_motor_bilateral_control/filtered_net_detector.hpp"'),
        ('if (time_ || parallel_enabled()) {',
         'if (time_ || parallel_enabled() || (!enabled && filtered_net_detector_)) {'),
        ('  bool net_unloading_memory_selected() const', '''  void select_filtered_net_detector(bool enabled)
  {
    if (time_ || parallel_enabled() || (enabled && !net_unloading_memory_)) {
      throw std::logic_error("Filtered NET detector requires unused nonparallel NET response");
    }
    filtered_net_detector_ = enabled;
  }
  bool filtered_net_detector_selected() const {return filtered_net_detector_;}
  double net_unloading_detector() const {return net_unloading_detector_;}
  bool net_unloading_memory_selected() const'''),
        ('net_unloading_play_ = 0.;', 'net_unloading_play_ = net_unloading_detector_ = 0.;'),
        ('if (net_unloading_memory_) {net_unloading_play_ = error;}',
         'if (net_unloading_memory_) {net_unloading_play_ = error;}\n'
         '      if (filtered_net_detector_) {net_unloading_detector_ = error;}'),
        ('      const auto step = surface_research::net_unloading_memory(free_state, error, net_unloading_play_);',
         '''      if (filtered_net_detector_) {
        const auto step = surface_research::filtered_net_detector(
          free_state, error, net_unloading_play_, net_unloading_detector_, dt);
        const double output = ratio_ * error + (1 - ratio_) * step.memory;
        if (!std::isfinite(output)) {throw std::runtime_error("Nonfinite filtered NET response");}
        filtered_ = step.memory; net_unloading_play_ = step.play;
        net_unloading_detector_ = step.detector; output_ = output;
        previous_ = error; time_ = acquisition_time;
        return output_;
      }
      const auto step = surface_research::net_unloading_memory(free_state, error, net_unloading_play_);'''),
        ('  bool net_unloading_memory_{false};',
         '  bool filtered_net_detector_{false};\n  double net_unloading_detector_{0.};\n'
         '  bool net_unloading_memory_{false};'),
    ])
    patch('probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp', [
        ('  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);', '''  if (c["filtered_net_detector"]) {
    const auto option=c["filtered_net_detector"];
    require(range && option.IsScalar() &&
      (option.Scalar()=="true" || option.Scalar()=="false"),
      "Filtered NET detector requires literal true/false on HF50 range");
    if (option.as<bool>()) {
      require(c["net_unloading_memory"] && c["net_unloading_memory"].as<bool>() &&
        (!c["c_fd_on_neutral_observation"] || !c["c_fd_on_neutral_observation"].as<bool>()),
        "Filtered NET detector requires NET and the original normal C stop");
    }
  }
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);'''),
        ('restored.remove("net_unloading_memory");',
         'restored.remove("net_unloading_memory"); restored.remove("filtered_net_detector");'),
    ])
    patch('probe/three_motor_rig/fixture.cpp', [
        ('    CommonVelocityResponse common_velocity_response(number(',
         '    if (c["filtered_net_detector"]) {spring_response.select_filtered_net_detector(c["filtered_net_detector"].as<bool>());}' + '\n'
         '    CommonVelocityResponse common_velocity_response(number('),
        (r'          << ", \"native_P_request\": 0',
         r'          << (spring_response.filtered_net_detector_selected() ? ", \"filtered_net_detector\": true, \"detector_transition_time\": 0.008" : "")' + '\n' +
         r'          << ", \"native_P_request\": 0'),
    ])
    target = source / 'include/dm_motor_bilateral_control/filtered_net_detector.hpp'
    assert not target.exists()
    shutil.copy2(Path(__file__).with_name('filtered_net_detector.hpp'), target)
