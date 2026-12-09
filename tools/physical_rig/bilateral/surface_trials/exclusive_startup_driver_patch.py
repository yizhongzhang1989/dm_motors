"""Private209 startup deadline and non-revivable target expiry.

Input must be the exact composition of frozen307 arbitration and315 sampling.
This does not modify an installed node. Default startup timeout remains zero;
20ms requires startup exclusive control. Runtime evidence is in session319.
"""
import hashlib

COMPOSED_SHA256 = '35c2604c0c5d6050822e46375a6fa88de29bfb38c7e1f803a01e90c50b47341b'


def stage(original):
    assert hashlib.sha256(original.encode()).hexdigest() == COMPOSED_SHA256
    text = original
    changes = []

    def rep(before, after):
        nonlocal text
        assert text.count(before) == 1, (before, text.count(before))
        text = text.replace(before, after)
        changes.append(dict(before=before, after=after))

    rep('  double target_deadline{0};','  double target_deadline{0};\n  double exclusive_first_target_deadline{0};')
    rep('  bool allow_short_source_output_observation_{false};','  bool allow_short_source_output_observation_{false};\n  double exclusive_initial_target_timeout_{0};')
    rep('    configure_single();\n    for(auto& axis:axes_) {', '''    exclusive_initial_target_timeout_=declare_parameter<double>(
      "exclusive_initial_target_timeout",0.,startup_only);
    if((exclusive_initial_target_timeout_!=0. && exclusive_initial_target_timeout_!=.020) ||
       (exclusive_initial_target_timeout_>0. && !require_exclusive_control)) {
      throw std::invalid_argument("exclusive initial target timeout requires0or20ms and startup exclusive control");
    }
    configure_single();
    for(auto& axis:axes_) {''')
    rep('    axis.exclusive.revoke_writer();\n    if (axis.disabled_observation.configured()) {','    axis.exclusive.revoke_writer();\n    axis.exclusive_first_target_deadline=0.;\n    if (axis.disabled_observation.configured()) {')
    rep('  template<typename Message>\n  void accept_target(', '''  void enable_with_exclusive_deadline(Axis& axis,double time)
  {
    reset_targets(axis);
    axis.bus->enable(axis.config.name,time);
    if(axis.exclusive.required() && exclusive_initial_target_timeout_>0.)
      axis.exclusive_first_target_deadline=time+exclusive_initial_target_timeout_;
  }

  template<typename Message>
  void accept_target(''')
    rep('    submit(axis, target, time);\n    axis.command_lifecycle=lifecycle;', '    submit(axis, target, time);\n    axis.exclusive_first_target_deadline=0.;\n    axis.command_lifecycle=lifecycle;')
    rep('              reset_targets(axis); axis.bus->enable(axis.config.name, time);','              enable_with_exclusive_deadline(axis,time);')
    rep('            reset_targets(axis);\n            axis.bus->enable(axis.config.name, steady_seconds());','            enable_with_exclusive_deadline(axis,steady_seconds());')
    rep('              if(axis->exclusive.expire(time))stop_axis(*axis,"Exclusive owner expired");', '''              if(axis->exclusive.expire(time))stop_axis(*axis,"Exclusive owner expired");
              // Expiry is checked before accepting a newly queued target.
              // A packet arriving after the old validity cannot revive its writer.
              if(axis->exclusive.required()) {
                if(axis->exclusive_first_target_deadline>0. &&
                   time>=axis->exclusive_first_target_deadline)
                  stop_axis(*axis,"Exclusive first target deadline expired");
                else if(axis->streamed_target && !axis->held_target && !axis->task &&
                        time>=axis->target_deadline)
                  stop_axis(*axis,"Exclusive writer validity expired");
              }''')
    restored = text
    for change in reversed(changes):
        assert restored.count(change['after']) == 1
        restored = restored.replace(change['after'], change['before'])
    assert restored == original
    return text, changes
