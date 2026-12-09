"""Stage discrete-gradient A/C mechanics in the frozen full K20 test fixture.

This changes simulation only. The controller, input trajectory, B dynamics,
event grid and original acceptance thresholds remain untouched. Legacy mode
is retained for exact regression. No hardware executable is produced here.
"""
import hashlib

FIXTURE_SHA256 = "5de3d3446b8a1d5125b3f1c54ef7bf17c533e12d6e7bee8f45033b4418805191"
PROFILE_SHA256 = "64943312164fefb66b18b1b8220296f2cb344c0aa27304b79a4a81da10b3cafe"


def stage_profile(original):
    """Keep the frozen parent profile strict while recognizing the new selector.

    The fixture validates allowed values and its exact protocol before physics.
    No other parent field is excluded from the existing equality check.
    """
    assert hashlib.sha256(original.encode()).hexdigest() == PROFILE_SHA256
    before = '  auto restored=YAML::Clone(c); restored.remove("known_free_follower_mode");'
    after = ('  auto restored=YAML::Clone(c); restored.remove("passive_ac_coupling"); '
             'restored.remove("passive_ac_substeps"); restored.remove("known_free_follower_mode");')
    assert original.count(before) == 1
    return original.replace(before, after), [dict(before=before, after=after)]


def stage(original):
    assert hashlib.sha256(original.encode()).hexdigest() == FIXTURE_SHA256
    result = original
    changes = []

    def replace(before, after):
        nonlocal result
        assert result.count(before) == 1, before
        result = result.replace(before, after)
        changes.append(dict(before=before, after=after))

    replace('#include "coupling.hpp"',
            '#include "coupling.hpp"\n#include "onset_coupled_step.hpp"')
    replace('    const auto ordinary_c26 = ordinary_k20_c26::read_selection(c);', '''    const auto ordinary_c26 = ordinary_k20_c26::read_selection(c);
    const bool passive_ac = c["passive_ac_coupling"] && c["passive_ac_coupling"].as<bool>();
    const int passive_substeps = c["passive_ac_substeps"] ? c["passive_ac_substeps"].as<int>() : 1;
    if ((passive_substeps!=1 && passive_substeps!=2 && passive_substeps!=4) ||
        (c["passive_ac_substeps"] && !passive_ac))
      throw std::invalid_argument("Explicit passive AC refinement must be1/2/4");
    if (passive_ac && (!native_c_mode || !ordinary_c26.enabled ||
        c["ac_contact_protocol"].as<std::string>()!="bilateral_unloaded26_C60D400_NOPI_K20_historical238_v1"))
      throw std::invalid_argument("Passive full fixture requires the frozen unloaded C60 K20 protocol");
    std::ofstream coupling_log;
    if (passive_ac) {
      coupling_log.open(std::string(argv[3])+".coupling.csv");
      if (!coupling_log) throw std::runtime_error("Cannot create coupling work log");
      coupling_log << std::setprecision(17)
        << "tick,substep,force,force_residual,work_residual,dissipation,depth,accepted_steps,q0,q1,energy0,energy1\\n";
    }''')
    replace('''        // No force is recomputed between these advances: all axes use the same old snapshot.
        for (size_t i = 0; i < motors.size(); ++i) {
          const double old_position = motors[i].state().position;
          motors[i].advance((k + 1) * dt);''', '''        // Passive A/C stepping commits both devices together, including after FD.
        // All command and feedback events still occur on the original outer grid.
        std::array<double,3> previous_positions{};
        for (size_t i=0;i<motors.size();++i) previous_positions[i]=motors[i].state().position;
        if (passive_ac) {
          if (!coupled || c_external!=0. || probe1!=0. || probe3!=0. || ab_contact)
            throw std::runtime_error("Unsupported external input in passive full fixture");
          std::array<dm_motor::simulation::VirtualMotor,2> pair{motors[0],motors[2]};
          for(int part=0;part<passive_substeps;++part) {
            const double begin=(k+double(part)/passive_substeps)*dt;
            const double end=(k+double(part+1)/passive_substeps)*dt;
            const double q0=pair[0].state().position+pair[1].state().position;
            const double energy0=link.evaluate(pair[0].state().position,pair[0].state().velocity,
              pair[1].state().position,pair[1].state().velocity).energy;
            const auto solved=surface_research::coupled_step(pair,link,begin,end);
            const double q1=pair[0].state().position+pair[1].state().position;
            const double energy1=link.evaluate(pair[0].state().position,pair[0].state().velocity,
              pair[1].state().position,pair[1].state().velocity).energy;
            coupling_log << k << ',' << part << ',' << solved.force << ',' << solved.force_residual
              << ',' << solved.work_residual << ',' << solved.dissipation << ',' << solved.depth
              << ',' << solved.accepted_steps << ',' << q0 << ',' << q1 << ',' << energy0 << ',' << energy1 << '\\n';
          }
          motors[0]=std::move(pair[0]);motors[2]=std::move(pair[1]);
        }
        for (size_t i = 0; i < motors.size(); ++i) {
          const double old_position = previous_positions[i];
          if (!passive_ac || i==1) motors[i].advance((k + 1) * dt);''')
    restored = result
    for change in reversed(changes):
        assert restored.count(change['after']) == 1
        restored = restored.replace(change['after'], change['before'])
    assert restored == original
    return result, changes
