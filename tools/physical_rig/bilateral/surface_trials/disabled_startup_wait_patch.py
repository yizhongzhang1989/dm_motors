"""Keep stationary acquisition bounded when actual V_BW verification is enabled.

The unchecked (V_BW=0) startup path retains its immediate stationary rejection:
it has no later disabled stationary gate. No threshold, timeout, controller
output or post-read validation is changed. This patch grants no hardware use.
"""


def node(text):
    old = '''      if (std::abs(axis.state->velocity) > 0.05 || std::abs(latest_[i]->velocity) > 0.05) {
        throw std::runtime_error("Hold both disabled motors stationary before starting");
      }'''
    new = '''      // With actual V_BW verification, the existing post-read stationary
      // gate waits while disabled within the unchanged ACQUIRING deadline.
      // The unchecked path has no such gate and must still reject here.
      if (required_velocity_bandwidth_ == 0 &&
        (std::abs(axis.state->velocity) > 0.05 || std::abs(latest_[i]->velocity) > 0.05)) {
        throw std::runtime_error("Hold both disabled motors stationary before starting");
      }'''
    if text.count(old) != 1:
        raise ValueError('Expected exactly one original startup stationary gate')
    return text.replace(old, new)
