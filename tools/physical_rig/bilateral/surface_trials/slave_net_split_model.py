"""Research fixture adapter: BASE master / original NET slave, no production deployment."""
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

    patch('probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp', [
        ('  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);', '''  if (c["slave_net_split"]) {
    const auto option=c["slave_net_split"];
    require(range && option.IsScalar() &&
      (option.Scalar()=="true" || option.Scalar()=="false"),
      "Slave NET split requires literal true/false on HF50 range");
    if (option.as<bool>()) {
      require(c["net_unloading_memory"] && c["net_unloading_memory"].as<bool>() &&
        (!c["c_fd_on_neutral_observation"] || !c["c_fd_on_neutral_observation"].as<bool>()),
        "Slave NET split requires NET and the original normal C stop");
    }
  }
  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);'''),
        ('restored.remove("net_unloading_memory");',
         'restored.remove("net_unloading_memory"); restored.remove("slave_net_split");'),
    ])
    patch('probe/three_motor_rig/fixture.cpp', [
        ('#include "zero_start_spring.hpp"',
         '#include "zero_start_spring.hpp"\n#include "slave_net_split.hpp"'),
        ('    if (c["net_unloading_memory"]) {spring_response.select_net_unloading_memory',
         '    SpringResponse master_spring_response=spring_response;\n'
         '    const bool slave_net_split=c["slave_net_split"] && c["slave_net_split"].as<bool>();\n'
         '    if (c["net_unloading_memory"]) {spring_response.select_net_unloading_memory'),
        ('              desired = surface_research::zero_start_reference(\n'
         '                spring_response, desired, *synchronized, settings);',
         '              desired = slave_net_split ? surface_research::slave_net_split_reference(\n'
         '                master_spring_response, spring_response, desired, *synchronized, settings) :\n'
         '                surface_research::zero_start_reference(\n'
         '                  spring_response, desired, *synchronized, settings);'),
        (r'          << ", \"native_P_request\": 0',
         r'          << (slave_net_split ? ", \"slave_net_split\": true, \"master_memory\": \"BASE\", \"slave_memory\": \"NET\", \"transient_reciprocity\": false" : "")' + '\n' +
         r'          << ", \"native_P_request\": 0'),
    ])
    target = source / 'probe/three_motor_rig/slave_net_split.hpp'
    assert not target.exists()
    shutil.copy2(Path(__file__).with_name('slave_net_split.hpp'), target)
