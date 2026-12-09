"""Adapt an isolated historical lower-contact fixture to causal moving release.

This changes protocol timing only. The resulting simulation uses historical
anchors; it cannot authorize hardware. It models 1 ms command/feedback delays,
but does not simulate ROS scheduling or source-service ACK latency.
"""
from pathlib import Path
import shutil


def install(source):
    rig = Path(source)/'probe/three_motor_rig'
    file = rig/'fixture.cpp'
    s = file.read_text()

    def change(before, after):
        nonlocal s
        assert s.count(before) == 1, (before[:100], s.count(before))
        s = s.replace(before, after)

    change('#include "contact26_witness.hpp"',
           '#include "contact26_witness.hpp"\n#include "contact_motion_detector.hpp"')
    change('    const bool c26_selected = t7_c26.enabled || ordinary_c26.enabled;', '''    const bool c26_selected = t7_c26.enabled || ordinary_c26.enabled;
    if (!ordinary_c26.contact_input || number("stiffness", 0.) != 500. ||
      number("spring_high_frequency_ratio", 0.) != .1 || number("spring_transition_time", 0.) != .5 ||
      number("local_damping", 0.) != .5 || number("coupling_damping", 0.) != .25)
      throw std::invalid_argument("Moving-contact prototype requires historical lower K500/B.5/D.25");''')
    change('    unsigned c_enable_count = 0;', '''    unsigned c_enable_count = 0;
    std::optional<contact_motion::Detector> moving_detector;
    std::optional<contact_motion::Event> moving_event;
    Tick moving_release_tick = -1;
    std::ofstream moving_samples(std::string(argv[3]) + ".motion.csv");
    if (!moving_samples) throw std::runtime_error("Cannot write delivered motion evidence");
    moving_samples << std::setprecision(17)
      << "axis,sequence,feedback_count,receive_time,host_time,position,absolute_valid,target_active,feedback_hex\\n";''')
    # Insert after the existing reported/native/phase guards, inside the exact
    # feedback delivery callback. No plant truth or future sample enters it.
    change('''          {c_off_after_stop = k;}
        }
      }
      if (finite_probe) {''', '''          {c_off_after_stop = k;}
        }
        if (moving_detector && probe_stop_at < 0) {
          const bool active = decoded->status == 1 && f.state.phase == dm_motor::Phase::Enabled &&
            (f.axis != 2 || c_stage_requested[3] < 0);
          moving_samples << f.axis + 1 << ',' << f.sequence << ',' << f.state.feedback_count
            << ',' << f.received * dt << ',' << now << ',' << f.state.absolute_position
            << ',' << f.state.absolute_position_valid << ',' << active << ',' << bytes(f.frame) << '\\n';
          const auto & event = moving_detector->observe({int(f.axis + 1), f.state.feedback_count,
            f.received * dt, now, f.state.absolute_position, f.state.absolute_position_valid, active});
          if (event && !moving_event) {
            moving_event = event; moving_release_tick = k;
            c_withdraw(k);
            probe_events << now << ",moving_contact_release,3," << event->relative_time << ",25.9\\n";
          }
        }
      }
      if (finite_probe) {''')
    change('''          c_enable_requested = k;
          const auto frames''', '''          c_enable_requested = k;
          moving_detector.emplace((k + PHYSICS_HZ * 96 / 1000) * dt, true);
          const auto frames''')
    change('''        const Tick done = go + (c26_selected ? PHYSICS_HZ * 26 : PHYSICS_HZ * 352 / 100);
        if (probe_stop_at < 0 && k >= done) {c_withdraw(k);}
        if (probe_stop_at < 0 && c_fd_requested < 0 && k >= done + PHYSICS_HZ / 10) {c_stop(k);}''', '''        if (!moving_event && k >= go + PHYSICS_HZ * 259 / 10)
          probe_fail(k, "moving_contact_event_missing", 2, (k - go) * dt, 25.9);
        if (moving_event && probe_stop_at < 0) {
          if (c_stage_observed[3] < 0 && k > moving_release_tick + PHYSICS_HZ / 250)
            probe_fail(k, "moving_contact_zero_observation_deadline", 2, (k-moving_release_tick)*dt, .004);
          if (c_fd_requested < 0 && c_stage_observed[3] >= 0 &&
            k >= c_stage_applied[3] + PHYSICS_HZ / 10) c_stop(k);
          if (probe_disable_applied[2] < 0 && k > moving_release_tick + PHYSICS_HZ * 19 / 100)
            probe_fail(k, "moving_contact_FD_deadline", 2, (k-moving_release_tick)*dt, .190);
          if (c_fd_requested >= 0 && probe_disable_confirmed[2] < 0 &&
            k > c_fd_requested + PHYSICS_HZ / 20)
            probe_fail(k, "moving_contact_FD_reply_deadline", 2, (k-c_fd_requested)*dt, .050);
        }''')
    change('''                const auto cycle = static_cast<size_t>((k - c_enable_requested) / period);''', '''                if (moving_event) {
                  c_mit(k, dm_motor::mit_frame(3, {}, pars[2].motor.mapping),
                    PendingCommand::CStage::SourceNeutral);
                  continue;
                }
                const auto cycle = static_cast<size_t>((k - c_enable_requested) / period);''')
    change('''          c_stage_requested[3] == c_stage_requested[2] + (c26_selected ? PHYSICS_HZ * 26 : PHYSICS_HZ * 352 / 100) &&
          c_fd_requested == c_stage_requested[3] + PHYSICS_HZ / 10 &&''', '''          moving_event && moving_release_tick == c_stage_requested[3] &&
          moving_release_tick >= c_stage_requested[2] + PHYSICS_HZ * 8 &&
          moving_release_tick < c_stage_requested[2] + PHYSICS_HZ * 259 / 10 &&
          c_stage_observed[3] <= moving_release_tick + PHYSICS_HZ / 250 &&
          c_fd_requested == c_stage_applied[3] + PHYSICS_HZ / 10 &&
          probe_disable_applied[2] <= moving_release_tick + PHYSICS_HZ * 19 / 100 &&
          probe_disable_confirmed[2] <= c_fd_requested + PHYSICS_HZ / 20 &&''')
    change('''          c_stage_mit_counts == (c26_selected ? t7_cp82d32_26::stage_counts : std::array<unsigned, 4>{{24, 24, 1760, 50}}) &&''', '''          c_stage_mit_counts[0] == 24 && c_stage_mit_counts[1] == 24 &&
          c_stage_mit_counts[2] == unsigned((moving_release_tick-c_stage_requested[2]+period-1)/period) &&
          c_stage_mit_counts[3] == unsigned(1 + (c_fd_requested-1-c_enable_requested)/period -
            (moving_release_tick-c_enable_requested)/period) &&''')
    change('''      if (sensitivity.enabled) {
        summary <<''', '''      summary << ",\\n  \\"moving_contact\\": {\\"protocol\\": \\"contact_moving_unload_v1\\", "
        << "\\"face\\": \\"lower\\", \\"historical_geometry_only\\": true, "
        << "\\"ROS_ACK_timing_simulated\\": false, \\"event\\": ";
      if (!moving_event) summary << "null";
      else {
        const auto & e = *moving_event;
        summary << "{\\"host_time\\": " << e.host_time << ", \\"relative_time\\": " << e.relative_time
          << ", \\"clearance_mrad\\": " << e.clearance_mrad << ", \\"axes\\": {";
        for (size_t i=0;i<3;++i) {
          const auto & a=e.axes[i];
          summary << (i ? "," : "") << "\\"" << i+1 << "\\": {\\"samples\\": " << a.samples
            << ", \\"delta_mrad\\": " << a.delta_mrad << ", \\"last_age_ms\\": " << a.last_age_ms
            << ", \\"last_feedback_count\\": " << a.last_count
            << ", \\"latest_host_time\\": " << a.latest_host_time << "}";
        }
        summary << "}}";
      }
      summary << "}";
      if (sensitivity.enabled) {
        summary <<'''.replace('\\"', '\\"'))
    file.chmod(0o644)
    file.write_text(s)
    shutil.copy2(Path(__file__).with_name('contact_motion_detector.hpp'), rig/'contact_motion_detector.hpp')
