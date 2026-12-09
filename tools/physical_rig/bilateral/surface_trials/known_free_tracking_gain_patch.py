"""Explicit fixed free-gain contrast on the existing K20/B-native-D1.3 node.

No hardware admission. Default20 preserves the previous candidate;40 is only
allowed with the already restricted extra-B-damping profile.
"""
def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError('Expected one frozen source fragment: ' + old[:100])
    return text.replace(old, new)


def follower(text):
    text = replace_once(text,
        'KnownFreeFollower(double lower, double upper, bool integral_enabled)',
        'KnownFreeFollower(double lower, double upper, bool integral_enabled, double free_gain=20.)')
    text = replace_once(text,
        ': lower_(lower), upper_(upper), integral_enabled_(integral_enabled) {',
        ': lower_(lower), upper_(upper), free_gain_(free_gain), integral_enabled_(integral_enabled) {\n'
        '    if ((free_gain!=20. && free_gain!=40.) || (free_gain==40. && integral_enabled))\n'
        '      throw std::invalid_argument("Only fixed free20 or free40/no-PI is supported");')
    text = replace_once(text, 'std::tanh(20.*error/.64)', 'std::tanh(free_gain_*error/.64)')
    text = replace_once(text, 'double lower_, upper_;', 'double lower_, upper_, free_gain_;')
    return text.replace('B uses direct K20 and optional PI.',
                        'B uses default free20 or the explicit fixed free40/no-PI contrast.')


def node(text):
    marker = '    known_free_enabled_=declare_parameter<bool>("known_free_follower_enabled",false,fixed);'
    text = replace_once(text, marker, marker + '\n'
        '    known_free_tracking_gain_=declare_parameter<double>("known_free_tracking_gain",20.,fixed);\n'
        '    if ((known_free_tracking_gain_!=20. && known_free_tracking_gain_!=40.) ||\n'
        '        (known_free_tracking_gain_==40. && (!known_free_enabled_ ||\n'
        '         !settings_.research_known_free_tunable || !settings_.research_free_slave_damping)))\n'
        '      throw std::invalid_argument("Free gain40 requires known-free K20 with B native damping1.3");')
    text = replace_once(text, 'known_free_follower_.emplace(known_lower,known_upper,false);',
                        'known_free_follower_.emplace(known_lower,known_upper,false,known_free_tracking_gain_);')
    text = replace_once(text, '"; known_free_tunable_NOPI_v1 free_K=20"',
                        '"; known_free_tunable_NOPI_v1 free_K="+std::to_string(known_free_tracking_gain_)')
    text = replace_once(text, '  bool known_free_enabled_{false};',
                        '  bool known_free_enabled_{false};\n  double known_free_tracking_gain_{20.};')
    return text
