"""Offline-only deterministic operator STOP injection into a frozen fixture.

Default five-argument execution is unchanged. A sixth exact integer physics
tick invokes the existing failure/STOP path; controller/plant equations and
all limits remain unchanged. This is a fault scenario, never a controller
trigger based on future external input.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    p=Path(source)/'probe/three_motor_rig/fixture.cpp'
    original=p.read_text();s=replace_once(original,'    if (argc != 5 || (std::string(argv[4]) != "0"',
        '    if ((argc != 5 && argc != 6) || (std::string(argv[4]) != "0"')
    needle='    const Tick moving_dispatch_delay = std::stoi(argv[4]) * (PHYSICS_HZ/1000);'
    s=replace_once(s,needle,needle+'''
    const Tick injected_stop_tick = argc == 6 ? std::stoll(argv[5]) : -1;
    if (argc == 6 && (std::to_string(injected_stop_tick) != argv[5] ||
      injected_stop_tick < PHYSICS_HZ/10 || injected_stop_tick > PHYSICS_HZ*27 ||
      injected_stop_tick % (PHYSICS_HZ/500) != 0)) {
      throw std::invalid_argument("STOP injection requires exact500Hz tick in [0.1,27]s");
    }''')
    needle='    for (Tick k = 0; k <= finish; ++k) {\n      const double now = k * dt;'
    s=replace_once(s,needle,needle+'''
      if (injected_stop_tick >= 0 && k == injected_stop_tick) {
        probe_fail(k, "injected_operator_STOP", 0, now, now);
      }''')
    p.chmod(0o644);p.write_text(s)
    return dict(path=str(p),source_only_three_insertion_edits=True,
                original_source=original,modified_source=s)
