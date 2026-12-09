"""Model-only dispatch-delay sensitivity; the existing4ms proof is unchanged."""
from pathlib import Path


def install(source):
    p=Path(source)/'probe/three_motor_rig/fixture.cpp';s=p.read_text()
    def change(before,after):
        nonlocal s
        assert s.count(before)==1,before
        s=s.replace(before,after)
    change('''    if (argc != 4) {
      throw std::runtime_error("Usage: three_motor_fixture MODELS.json CASE.json TRACE.csv");
    }''','''    if (argc != 5 || (std::string(argv[4]) != "0" && std::string(argv[4]) != "1" &&
      std::string(argv[4]) != "2" && std::string(argv[4]) != "3")) {
      throw std::runtime_error("Require MODELS CASE TRACE dispatch_ms=0|1|2|3;3 is a deadline-failure test");
    }
    const Tick moving_dispatch_delay = std::stoi(argv[4]) * (PHYSICS_HZ/1000);''')
    change('''            moving_event = event; moving_release_tick = k;
            c_withdraw(k);''','''            moving_event = event; moving_release_tick = k;
            if (moving_dispatch_delay == 0) c_withdraw(k);''')
    change('''        if (moving_event && probe_stop_at < 0) {
          if (c_stage_observed[3]''','''        if (moving_event && probe_stop_at < 0) {
          if (c_stage_requested[3] < 0 && k >= moving_release_tick + moving_dispatch_delay)
            c_withdraw(k);
          if (c_stage_observed[3]''')
    change('''                if (moving_event) {
                  c_mit''','''                if (c_stage_requested[3] >= 0) {
                  c_mit''')
    change('moving_event && moving_release_tick == c_stage_requested[3] &&',
           'moving_event && moving_release_tick + moving_dispatch_delay == c_stage_requested[3] &&')
    change('c_stage_mit_counts[2] == unsigned((moving_release_tick-c_stage_requested[2]+period-1)/period) &&',
           'c_stage_mit_counts[2] == unsigned((c_stage_requested[3]-c_stage_requested[2]+period-1)/period) &&')
    change('(moving_release_tick-c_enable_requested)/period) &&',
           '(c_stage_requested[3]-c_enable_requested)/period) &&')
    prefix = r'      summary << ",\n  \"moving_contact\":'
    inserted = r'      summary << ",\n  \"moving_dispatch_delay_ms\": " << moving_dispatch_delay * dt * 1000;'
    change(prefix, inserted+'\n'+prefix)
    p.chmod(0o644);p.write_text(s)


def auditor(path):
    """Adapt only plan cutoff to the explicitly modelled source-dispatch tick."""
    p=Path(path);s=p.read_text()
    before="    assert int(zero_rows[0]['send_tick']) == end_tick"
    assert s.count(before)==1
    s=s.replace(before,"    cutoff_tick = int(zero_rows[0]['send_tick'])\n"
        "    delay_ms = summary['moving_dispatch_delay_ms']\n"
        "    assert delay_ms in (0,1,2) and cutoff_tick-end_tick == round(delay_ms*32)")
    s=s.replace('go_tick <= tick < end_tick:', 'go_tick <= tick < cutoff_tick:')
    s=s.replace("if end_tick <= tick < int(cfd[0]['send_tick']):", "if cutoff_tick <= tick < int(cfd[0]['send_tick']):")
    s=s.replace('assert count == (end_tick-go_tick+63)//64', 'assert count == (cutoff_tick-go_tick+63)//64')
    p.write_text(s)
