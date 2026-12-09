"""Model-only causal counterfactual: remove friction from A or C separately.

This is not a new calibration or realizable hardware configuration. Admit only
saved J1/original A-C/upper200, K500 mode14 B.65/D.3; B hypotheses, loading input,
controller, device timing and all physical guards remain as selected before.
"""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source = Path(source)
    p = source / 'probe/three_motor_rig/ordinary_k20_cp82d32_26_profile.hpp'
    text = replace_once(p.read_text(),
        'struct Selection : t7_cp82d32_26::Selection {bool contact_input{false};};',
        'struct Selection : t7_cp82d32_26::Selection {bool contact_input{false}; int diagnostic_zero_axis{0};};')
    token = 'inline void validate_model(const YAML::Node & models,const Selection & s,const std::string & hypothesis)\n{'
    text = replace_once(text, token, token + '''
  if(s.diagnostic_zero_axis!=0) {
    require(s.diagnostic_zero_axis==1 || s.diagnostic_zero_axis==3,"Unselected diagnostic friction axis");
    require(s.inertia_factor==1 && !s.zero_friction && s.upper_stiffness==200. && s.stiffness==500.,
      "Split friction requires selected diagnostic geometry");
    auto restored=YAML::Clone(models);
    const std::string name=s.diagnostic_zero_axis==1 ? "motor_1" : "motor_3";
    for(const char * key:{"coulomb_friction","viscous_friction","static_friction"}) {
      require(models["motors"][name]["parameters"][key].as<double>()==0.,
        "Diagnostic axis must have exactly zero selected friction terms");
    }
    auto p=restored["motors"][name]["parameters"];
    p["coulomb_friction"]=s.diagnostic_zero_axis==1 ? .1470528020277679 : .10958108069236736;
    p["viscous_friction"]=s.diagnostic_zero_axis==1 ? .009665463671690223 : .017122812763445072;
    p["static_friction"]=.1700257965153954;
    Selection base=s; base.diagnostic_zero_axis=0;
    validate_model(restored,base,hypothesis); return;
  }
''')
    token = '  const auto old=YAML::LoadFile(t7_cp82d32_26::parent_case);'
    text = replace_once(text, token, '''  if(c["diagnostic_zero_axis"]) {
    s.diagnostic_zero_axis=c["diagnostic_zero_axis"].as<int>();
    require((s.diagnostic_zero_axis==1 || s.diagnostic_zero_axis==3) &&
      s.inertia_factor==1 && !s.zero_friction && s.upper_stiffness==200. && s.stiffness==500. &&
      c["progress_assist_mode"].as<int>()==14 && c["local_damping"].as<double>()==.65 &&
      c["coupling_damping"].as<double>()==.3,"Unselected split-friction counterfactual");
  }
''' + token)
    text = replace_once(text, 'restored.remove("progress_assist_mode");',
                        'restored.remove("progress_assist_mode"); restored.remove("diagnostic_zero_axis");')
    p.chmod(0o644); p.write_text(text)
    p = source / 'probe/three_motor_rig/fixture.cpp'
    token = '          << ", \\"ac_friction_condition\\": \\"" << (ordinary_c26.zero_friction ? "zero" : "original")'
    # Keep baseline summary bytes unchanged unless the diagnostic is selected.
    text = replace_once(p.read_text(), token,
                        '          << (ordinary_c26.diagnostic_zero_axis ? std::string(", \\"diagnostic_zero_axis\\": ")+std::to_string(ordinary_c26.diagnostic_zero_axis) : std::string())\n' + token)
    p.chmod(0o644); p.write_text(text)
