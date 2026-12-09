"""Install the explicit offline inactive-spring contrast in a copied fixture."""
from pathlib import Path


def replace_once(text, old, new):
    assert text.count(old) == 1, (old, text.count(old))
    return text.replace(old, new)


def install(source):
    rig = Path(source) / 'probe/three_motor_rig'
    (rig / 'inactive_spring_memory.hpp').write_bytes(
        Path(__file__).with_name('inactive_spring_memory.hpp').read_bytes())
    path = rig / 'ordinary_k20_cp82d32_26_profile.hpp'
    text = path.read_text()
    text = replace_once(text, '  if(c["bounded_contact_release"]) {', '''  if(c["inactive_spring_memory"]) {
    require(c["inactive_spring_memory"].IsScalar() && c["inactive_spring_memory"].as<bool>() &&
      transition.enabled && c["bounded_contact_release"].as<bool>(),
      "Inactive spring contrast requires explicit bounded synthetic contact");
  }
  if(c["bounded_contact_release"]) {''')
    text = replace_once(text, 'auto restored=YAML::Clone(c); restored.remove("bounded_contact_release");',
                        'auto restored=YAML::Clone(c); restored.remove("inactive_spring_memory"); restored.remove("bounded_contact_release");')
    path.chmod(0o644)
    path.write_text(text)
    path = rig / 'fixture.cpp'
    text = '#include "inactive_spring_memory.hpp"\n' + path.read_text()
    text = replace_once(text, '    const bool bounded_contact_release=', '''    const bool inactive_spring_memory=c["inactive_spring_memory"] && c["inactive_spring_memory"].as<bool>();
    std::ofstream inactive_spring_trace;
    if(inactive_spring_memory) {
      inactive_spring_trace.open(std::string(argv[3])+".inactive-spring.csv");
      if(!inactive_spring_trace)throw std::runtime_error("Cannot write inactive-spring evidence");
      inactive_spring_trace<<std::setprecision(17)<<"tick,time,weight,reset,prior_time,prior_input,prior_filtered,prior_output,input,filtered,output,ratio,tau\\n";
    }
    const bool bounded_contact_release=''')
    text = replace_once(text, '''              desired = surface_research::zero_start_reference(
                spring_response, desired, *synchronized, settings);''', '''              if(inactive_spring_memory) {
                const double weight=known_free_follower.contact_weight(synchronized->position[1]);
                const auto previous_time=spring_response.time();
                const bool reset=spring_response.enabled() && weight==0. &&
                  (!previous_time || synchronized->time>*previous_time);
                const double old_input=spring_response.input(),old_filtered=spring_response.filtered(),old_output=spring_response.output();
                desired=surface_research::inactive_spring_reference(
                  spring_response,desired,*synchronized,settings,weight);
                inactive_spring_trace<<k<<','<<synchronized->time<<','<<weight<<','<<reset<<','
                  <<previous_time.value_or(-1.)<<','<<old_input<<','<<old_filtered<<','<<old_output<<','
                  <<spring_response.input()<<','<<spring_response.filtered()<<','<<spring_response.output()<<','
                  <<spring_response.ratio()<<','<<spring_response.transition_time()<<'\\n';
                if(!inactive_spring_trace)throw std::runtime_error("Inactive-spring trace failed");
              } else {
                desired = surface_research::zero_start_reference(
                  spring_response, desired, *synchronized, settings);
              }''')
    path.chmod(0o644)
    path.write_text(text)
