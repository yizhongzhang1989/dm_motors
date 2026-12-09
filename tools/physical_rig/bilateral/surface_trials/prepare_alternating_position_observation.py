"""Prepare an isolated diagnostic node; this module never launches hardware.

The opt-in alternates RID80/81 only on the existing long-source MIT observation
lane. Disabled, mode4 and short-source reads retain the selected RID81 policy.
The transaction implementation, force commands and 8 ms cadence are unchanged.
"""
from pathlib import Path


def transform(root):
    path = Path(root) / 'src/motor_node.cpp'
    original = path.read_text()
    source = original
    changes = []

    def replace(old, new):
        nonlocal source
        if source.count(old) != 1:
            raise ValueError(f'Unexpected node source: {old[:90]!r}, count={source.count(old)}')
        source = source.replace(old, new)
        changes.append(dict(before=old, after=new))

    replace('  PositionObservationSchedule observation_schedule;',
            '  PositionObservationSchedule observation_schedule;\n'
            '  uint8_t next_long_observation_register{80};')
    replace('  bool allow_short_source_output_observation_{false};',
            '  bool allow_short_source_output_observation_{false};\n'
            '  bool alternate_long_source_position_observation_{false};')
    replace('''    allow_short_source_output_observation_ = declare_parameter<bool>(
      "allow_short_source_output_observation", false, startup_only);''', '''    alternate_long_source_position_observation_ = declare_parameter<bool>(
      "alternate_long_source_position_observation", false, startup_only);
    if (alternate_long_source_position_observation_ &&
      (native_position_observation_rate_ != 125 || position_observation_register_ != 81)) {
      throw std::invalid_argument("alternating long-source observation requires native125Hz output81 selection");
    }
    allow_short_source_output_observation_ = declare_parameter<bool>(
      "allow_short_source_output_observation", false, startup_only);''')
    replace('''      // Exactly one selected sensor on one cadence. Existing p_m topic/type and
      // startup absolute-coordinate anchoring remain register80 only.''', '''      // One transaction on one cadence, including the optional long-source
      // alternation. Sensor topics/types and startup anchoring stay separate.''')
    replace('''      if (position_observation_register_ == 80) {
        axis.position_observation_publisher''', '''      if (position_observation_register_ == 80 || alternate_long_source_position_observation_) {
        axis.position_observation_publisher''')
    replace('''      } else {
        axis.output_position_observation_publisher''', '''      }
      if (position_observation_register_ == 81) {
        axis.output_position_observation_publisher''')
    replace('''          if (sample.context.register_address != position_observation_register_) {''', '''          const bool alternate_motor = alternate_long_source_position_observation_ &&
            sample.context.register_address == 80 && !sample.context.disabled_read_only &&
            !sample.context.retire_when_source_ends;
          if (sample.context.register_address != position_observation_register_ && !alternate_motor) {''')
    replace('''      schedule.bind(*identity, static_cast<uint64_t>(time * 1e9), observation_cadence(*identity));''', '''      schedule.bind(*identity, static_cast<uint64_t>(time * 1e9), observation_cadence(*identity));
      axis.next_long_observation_register = 80;''')
    replace('''    const auto expected = *identity;
    const uint64_t epoch = schedule.epoch();''', '''    // Do not shorten source eligibility for RID80 or alter mode4/disabled
    // observation. The stable schedule identifies the startup policy/source;
    // the transaction context below identifies the actual requested sensor.
    const bool alternate = alternate_long_source_position_observation_ &&
      !identity->disabled_read_only && !short_live_output &&
      axis.bus->snapshot(axis.config.name, time).mode == Mode::Mit;
    const uint8_t register_address = alternate ?
      axis.next_long_observation_register : identity->register_address;
    const auto expected = *identity;
    const uint64_t epoch = schedule.epoch();''')
    replace('''      expected.register_address, expected.disabled_read_only,
      expected.disabled_read_only ? valid_until_ns : uint64_t{0}, short_live_output};''', '''      register_address, expected.disabled_read_only,
      expected.disabled_read_only ? valid_until_ns : uint64_t{0}, short_live_output};''')
    replace('''      context, valid_source, valid_lineage)) {schedule.missed();}''', '''      context, valid_source, valid_lineage)) {schedule.missed();}
    else if (alternate) {
      // Busy/rejected slots do not consume a sensor turn. A submitted read may
      // still retire or time out under the existing single-pending rules.
      axis.next_long_observation_register = register_address == 80 ? 81 : 80;
    }''')
    # Apply only after every source match succeeded, preserving an unexpected
    # snapshot unchanged. A second application intentionally fails closed.
    path.write_text(source)
    return dict(file=str(path), changes=changes, default_off=True,
                active_cadence_ns=8_000_000, maximum_pending=1,
                runtime_changed=False, hardware_admission=False)
