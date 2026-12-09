"""Stage one fixed integral-permission contrast into the frozen full model.

No production controller is edited. The default path remains byte-identical in
its model outputs. The opt-in is limited to the corrected K20 free-space fixture.
"""
import hashlib

FIXTURE_SHA256 = "3bf77d8874b48aca2211b4d73724ccdef022fa92abf7ba96333596d812ab8c11"
PROFILE_SHA256 = "9bc41ff6c95aa0c61f89a2211ad68a816084995cd7ec3e070f228cf703f1eeb7"


def stage(original, profile=False):
    expected = PROFILE_SHA256 if profile else FIXTURE_SHA256
    assert hashlib.sha256(original.encode()).hexdigest() == expected
    if profile:
        edits = [("auto restored=YAML::Clone(c); restored.remove(\"passive_ac_coupling\");",
                  "auto restored=YAML::Clone(c); restored.remove(\"motion_gated_free_integral\"); restored.remove(\"motion_integral_continuous_unwind\"); restored.remove(\"passive_ac_coupling\");")]
    else:
        edits = [
            ('#include "known_free_follower.hpp"',
             '#include "known_free_follower.hpp"\n#include "motion_gated_free_integral.hpp"'),
            ('    surface_research::KnownFreeSendModel model_send', '''    const bool motion_integral=c["motion_gated_free_integral"] &&
      c["motion_gated_free_integral"].as<bool>();
    if (motion_integral && (!passive_ac || known_free_mode!=1 ||
        !c["known_free_gain"] || c["known_free_gain"].as<double>()!=20.))
      throw std::invalid_argument("Motion integral requires passive K20 no-PI free follower");
    const bool continuous_unwind=c["motion_integral_continuous_unwind"] &&
      c["motion_integral_continuous_unwind"].as<bool>();
    if (continuous_unwind && !motion_integral)
      throw std::invalid_argument("Continuous unwind requires motion-gated integral");
    surface_research::MotionGatedFreeIntegral free_integral(!continuous_unwind);
    std::ofstream integral_trace;
    if (motion_integral) {
      integral_trace.open(std::string(argv[3])+".motion-integral.csv");
      if (!integral_trace) throw std::runtime_error("Cannot create motion integral log");
      integral_trace<<std::setprecision(17)
        <<"tick,time,qa,error,contact_weight,direction,integral,event_time,sign,events,permitted\\n";
    }
    surface_research::KnownFreeSendModel model_send'''),
            ('slave_progress_hold.reset(); known_free_follower.reset(); model_send.withdraw(k);',
             'slave_progress_hold.reset(); known_free_follower.reset(); free_integral.reset(); model_send.withdraw(k);'),
            ('                const auto step=known_free_follower.update',
             '                auto step=known_free_follower.update'),
            ('                desired[0].v+=step.extra_velocity_a;', '''                if (motion_integral) {
                  const auto memory=free_integral.update(synchronized->time,
                    synchronized->position[0],step.error,step.contact_weight,settings.direction);
                  step.integral=memory.integral;
                  step.extra_ff[1]+=(1.-step.contact_weight)*memory.integral;
                  integral_trace<<k<<','<<synchronized->time<<','<<synchronized->position[0]<<','
                    <<step.error<<','<<step.contact_weight<<','<<settings.direction<<','
                    <<memory.integral<<','<<memory.event_time<<','<<memory.motion_sign<<','
                    <<memory.events<<','<<memory.permitted<<'\\n';
                  if (!integral_trace) throw std::runtime_error("Motion integral trace failed");
                }
                desired[0].v+=step.extra_velocity_a;'''),
        ]
    changed = original
    for before, after in edits:
        assert changed.count(before) == 1, before
        changed = changed.replace(before, after)
    restored = changed
    for before, after in reversed(edits):
        assert restored.count(after) == 1
        restored = restored.replace(after, before)
    assert restored == original
    return changed, [dict(before=before, after=after) for before, after in edits]
