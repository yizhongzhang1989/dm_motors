"""Model-only adapter for the archived contact26 fixture. Never sends motor commands.

The C actuator on the master is sign inverted relative to A; positive loading
pushes B toward its lower stop. The selected-side wall is the original upper
wall reflected around the midpoint of the two independently scouted endpoints.
All plant coordinates, friction, encoder quantization and control laws stay in
their actual frames. Guards still watch the complete native P+D+FF torque.
"""
from pathlib import Path


def replace_once(text, before, after):
    if text.count(before) != 1:
        raise ValueError(f'Unexpected model source at {before[:80]}')
    return text.replace(before, after)


def edit_file(path, pairs):
    text = path.read_text()
    for before, after in pairs:
        text = replace_once(text, before, after)
    path.chmod(0o644)
    path.write_text(text)


def install(source, *, local_damping=1., coupling_damping=0.):
    rig = Path(source) / 'probe/three_motor_rig'
    # Swap the penalties in the *real coordinate*, keeping the opposite stop
    # active as an independently guarded object. Do not reflect a large angle
    # twice to derive penetration (would lose precision at one-code edges).
    wall = '''inline ac_contact::Wall wall(double q,double v,const Selection & s)
{
  require(s.enabled && (s.upper_stiffness==200. || s.upper_stiffness==20000.),"Unselected lower-face corner");
  auto r=ac_contact::wall(q,v,true);
  r.lower_torque=r.lower_penetration<0. ? std::max(0.,-s.upper_stiffness*r.lower_penetration-2.*v) : 0.;
  r.energy=.5*s.upper_stiffness*r.lower_penetration*r.lower_penetration+
    .5*200.*r.upper_penetration*r.upper_penetration;
  return r;
}'''
    D, B = str(float(coupling_damping)), str(float(local_damping))
    edit_file(rig/'ordinary_k20_cp82d32_26_profile.hpp', [
        ('using t7_cp82d32_26::wall;', wall),
        ('c["coupling_damping"].as<double>()==0. && c["local_damping"].as<double>()==1.',
         f'c["coupling_damping"].as<double>()=={D} && c["local_damping"].as<double>()=={B}'),
        ('s.coupling_damping==0. && s.local_damping==1.', f's.coupling_damping=={D} && s.local_damping=={B}'),
        ('native_gains(s).kd==1.',f'native_gains(s).kd==2*{D}+{B}')])
    edit_file(rig/'contact26_witness.hpp', [
        ('wall.upper_penetration>0. && wall.upper_torque<0.', 'wall.lower_penetration<0. && wall.lower_torque>0.'),
        ('q<ac_contact::upper && wall.upper_penetration==0. &&\n      wall.upper_torque==0. && wall.lower_penetration==0.',
         'q>ac_contact::lower && wall.lower_penetration==0. &&\n      wall.lower_torque==0. && wall.upper_penetration==0.')])
    f = rig/'fixture.cpp'
    txt = f.read_text()
    txt = replace_once(txt,'contact_face = ac_contact::Face::Upper; lower_rigid = false;',
                       'contact_face = ordinary_c26.contact_input ? ac_contact::Face::Lower : ac_contact::Face::Upper; lower_rigid = ordinary_c26.contact_input;')
    txt = txt.replace("<< ',' << ac_contact::upper << '\\n';","<< ',' << ac_contact::lower << '\\n';")
    txt = replace_once(txt,'contact26_upper_penetration,contact26_load_', 'contact26_lower_penetration,contact26_load_')
    txt = replace_once(txt,"trace << ',' << wall_force.upper_penetration << ',' << reverse_contact_witness.",
                       "trace << ',' << -wall_force.lower_penetration << ',' << reverse_contact_witness.")
    txt = replace_once(txt,'(c26_selected ? "selected_upper_penalty" :','(ordinary_c26.contact_input ? "selected_lower_penalty" : c26_selected ? "selected_upper_penalty" :')
    txt = txt.replace(r'\"upper_stiffness\": " << ordinary_c26.upper_stiffness', r'\"lower_stiffness\": " << ordinary_c26.upper_stiffness')
    txt = txt.replace(r'\"shelf_ratio\": 1, \"native_P_request\": 0, \"native_D_request\": 1,',
                      r'\"shelf_ratio\": " << spring_response.ratio() << ", \"native_P_request\": 0, \"native_D_request\": " << dm_motor_bilateral_control::native_gains(settings).kd << ",')
    f.chmod(0o644)
    f.write_text(txt)
