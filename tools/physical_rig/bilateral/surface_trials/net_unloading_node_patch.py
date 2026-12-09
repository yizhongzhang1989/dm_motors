"""Explicit, default-off reuse of the existing net-memory research law.

Only the isolated tunable known-free controller is eligible. This patch does
not change native admission, acquisition timing, source protection or STOP.
"""
from source_priority import replace_once


def node(text):
    text = replace_once(text, '    set_parameters({rclcpp::Parameter("max_torque", 0.0),', '''    net_unloading_enabled_=declare_parameter<bool>("net_unloading_memory_enabled",false,fixed);
    if(net_unloading_enabled_) {
      if(!settings_.research_known_free_tunable || !known_free_enabled_ ||
         !settings_.research_free_slave_damping || known_free_tracking_gain_!=40.)
        throw std::invalid_argument("Net unloading requires the tunable free40/extraB research profile");
      spring_response_->select_net_unloading_memory(true);
    }
    set_parameters({rclcpp::Parameter("max_torque", 0.0),''')
    text = replace_once(text, '            validate_settings(candidate,&shape,&spring);',
        '            if(net_unloading_enabled_) spring.select_net_unloading_memory(true);\n'
        '            validate_settings(candidate,&shape,&spring);')
    text = replace_once(text, '    if (research_t7_) {\n      state.message',
        '    if(net_unloading_enabled_) state.message += "; net_unloading_memory=1 halfwidth=25/65535 forgetting_distance=50/65535";\n'
        '    if (research_t7_) {\n      state.message')
    text = replace_once(text, '  std::string research_profile_;',
        '  std::string research_profile_;\n  bool net_unloading_enabled_{false};')
    return text
