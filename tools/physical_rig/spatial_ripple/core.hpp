#pragma once

#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <stdexcept>

// Pure finite-trial arithmetic. No ROS, transport, ENABLE, or STOP operation.
namespace spatial_ripple {
constexpr double pi = 3.141592653589793238462643383279502884;
struct Target { double position{}, velocity{}, kp{}, kd{}, torque{}; };
struct Feedback {
  std::uint64_t count{};
  double receive_time{}, callback_time{}, position{};
  // Supplied by the adapter after its separate State/bus/session verification.
  // This is NOT a field on the hardware MotorFeedback message.
  std::uint64_t identity{};
};
struct Component { int order; double beta_real, beta_imag, h_real, h_imag; };
struct Config {
  double alpha{.25}, design_velocity{-.29}, lead_seconds{.0023};
  double phase_anchor{-311.1932146965627};
  double quantum{20. / 4095.};
  int cap_codes{6};
  double feedback_age_limit{.010}, step_gap_limit{.006};
  double taper_start{.8}, full_start{2.05}, full_end{8.05}, taper_end{9.3};
  double neutral_start{10.05}, duration{15.1};
  std::array<Component, 3> components{{
    {720, .00017585805072899488, -.00026408429291870095,
      -.003711941775949408, -.007542326230616087},
    {840, -.0002637285068230067, -.000060009261928468255,
      -.010129606272420493, -.0048384724457705905},
    {960, .000030796423540938034, .00027138722380521015,
      -.008693922777134943, .0009530646951103149}
  }};

  void validate() const {
    if (alpha != .25 || design_velocity != -.29 || lead_seconds != .0023 ||
        quantum != 20. / 4095. || cap_codes != 6 || feedback_age_limit != .010 ||
        step_gap_limit != .006 || taper_start != .8 || full_start != 2.05 ||
        full_end != 8.05 || taper_end != 9.3 || neutral_start != 10.05 || duration != 15.1 ||
        !std::isfinite(phase_anchor) || std::abs(phase_anchor) > 350.) {
      throw std::invalid_argument("Not the frozen spatial-ripple configuration");
    }
    double triangle_bound = 0;
    for (std::size_t i = 0; i < components.size(); ++i) {
      const auto &c = components[i];
      if (c.order != 720 + 120 * static_cast<int>(i) ||
          !std::isfinite(c.beta_real) || !std::isfinite(c.beta_imag) ||
          !std::isfinite(c.h_real) || !std::isfinite(c.h_imag)) {
        throw std::invalid_argument("Invalid frozen spatial component");
      }
      const std::complex<double> b(c.beta_real, c.beta_imag), h(c.h_real, c.h_imag);
      if (std::abs(b) > .001 || std::abs(h) < 1e-6) {
        throw std::invalid_argument("Invalid spatial component magnitude");
      }
      triangle_bound += alpha * std::abs(b) / std::abs(h);
    }
    // Guarantees round-to-nearest cannot require a value outside the hard cap.
    if (!(triangle_bound < (cap_codes - .5) * quantum)) {
      throw std::invalid_argument("Spatial correction lacks quantization headroom");
    }
  }
};

enum class Fault {
  None, IdentityMismatch, InvalidFeedback, FeedbackRegression, DuplicateMismatch,
  ClockRegression, FutureFeedback, MissingFeedback, StaleFeedback, LoopGap,
  InvalidBase, ModeChanged, Clipped, NotStarted, StartedTwice, External
};
inline const char *fault_name(Fault f) {
  switch (f) {
    case Fault::None: return "none";
    case Fault::IdentityMismatch: return "identity_mismatch";
    case Fault::InvalidFeedback: return "invalid_feedback";
    case Fault::FeedbackRegression: return "feedback_regression";
    case Fault::DuplicateMismatch: return "duplicate_mismatch";
    case Fault::ClockRegression: return "clock_regression";
    case Fault::FutureFeedback: return "future_feedback";
    case Fault::MissingFeedback: return "missing_feedback";
    case Fault::StaleFeedback: return "stale_feedback";
    case Fault::LoopGap: return "loop_gap";
    case Fault::InvalidBase: return "invalid_base";
    case Fault::ModeChanged: return "mode_changed";
    case Fault::Clipped: return "clipped";
    case Fault::NotStarted: return "not_started";
    case Fault::StartedTwice: return "started_twice";
    case Fault::External: return "external";
  }
  return "unknown";
}
struct Step {
  Target target{};
  double elapsed{}, envelope{}, raw_phase_position{}, advanced_phase_position{};
  double shadow_unwindowed{}, shadow_windowed{}, source_age{};
  int rounded_code{}, candidate_code{}, applied_code{};
  bool clipped{}, finished{};
  Feedback feedback{};
  Fault fault{Fault::None};
};

class Core {
public:
  Core(Config config, std::uint64_t expected_identity)
  : config_(config), identity_(expected_identity) {
    config_.validate();
    if (identity_ == 0) throw std::invalid_argument("Verified identity token required");
  }
  Fault fault() const { return fault_; }
  void fail(Fault reason = Fault::External) {
    if (fault_ == Fault::None && reason != Fault::None) fault_ = reason;
  }
  bool observe(const Feedback &f) {
    if (fault_ != Fault::None) return false;
    if (f.identity != identity_) { fail(Fault::IdentityMismatch); return false; }
    if (f.count == 0 || !std::isfinite(f.receive_time) || !std::isfinite(f.callback_time) ||
        !std::isfinite(f.position) || f.receive_time < 0 || std::abs(f.position) >= 350.) {
      fail(Fault::InvalidFeedback); return false;
    }
    if (f.receive_time > f.callback_time) { fail(Fault::FutureFeedback); return false; }
    if (have_feedback_) {
      if (f.count == feedback_.count) {
        if (f.receive_time != feedback_.receive_time || f.position != feedback_.position) {
          fail(Fault::DuplicateMismatch); return false;
        }
        return true;  // A repeated DDS message never refreshes its original age.
      }
      if (f.count < feedback_.count || f.receive_time <= feedback_.receive_time ||
          f.callback_time < feedback_.callback_time) {
        fail(Fault::FeedbackRegression); return false;
      }
    }
    feedback_ = f; have_feedback_ = true;
    return true;
  }
  bool start(double now) {
    if (fault_ != Fault::None) return false;
    if (started_) { fail(Fault::StartedTwice); return false; }
    if (!fresh(now)) return false;
    start_ = last_step_ = now; started_ = true;
    return true;
  }
  Step sample(double now, const Target &base, bool apply) {
    Step out;
    out.feedback = feedback_;
    out.raw_phase_position = feedback_.position;
    out.advanced_phase_position = feedback_.position + config_.design_velocity * config_.lead_seconds;
    out.source_age = now - feedback_.receive_time;
    out.elapsed = started_ ? now - start_ : 0;
    out.finished = started_ && out.elapsed >= config_.duration;
    if (!started_) fail(Fault::NotStarted);
    if (!std::isfinite(now) || (started_ && now < last_step_)) fail(Fault::ClockRegression);
    if (started_ && now - last_step_ > config_.step_gap_limit) fail(Fault::LoopGap);
    if (mode_set_ && apply != apply_) fail(Fault::ModeChanged);
    if (!mode_set_) { apply_ = apply; mode_set_ = true; }
    if (fault_ == Fault::None) fresh(now);
    if (fault_ == Fault::None && !valid_base(base, out.elapsed)) fail(Fault::InvalidBase);
    if (fault_ != Fault::None) { out.fault = fault_; return out; }
    last_step_ = now;
    out.target = base;  // Shadow mode preserves every supplied plan field exactly.
    out.envelope = envelope(out.elapsed);
    for (const auto &c : config_.components) {
      const std::complex<double> beta(c.beta_real, c.beta_imag), H(c.h_real, c.h_imag);
      // q decreases: the temporal frequency is negative. Do not divide by H(+w).
      const auto coefficient = -config_.alpha * beta / std::conj(H);
      const double phase = std::remainder(c.order *
        (out.advanced_phase_position - config_.phase_anchor), 2 * pi);
      out.shadow_unwindowed += coefficient.real() * std::cos(phase) -
        coefficient.imag() * std::sin(phase);
    }
    out.shadow_windowed = out.envelope * out.shadow_unwindowed;
    out.rounded_code = static_cast<int>(std::llround(out.shadow_windowed / config_.quantum));
    out.candidate_code = out.rounded_code < -config_.cap_codes ? -config_.cap_codes :
      out.rounded_code > config_.cap_codes ? config_.cap_codes : out.rounded_code;
    out.clipped = out.candidate_code != out.rounded_code;
    if (out.clipped) {
      fail(Fault::Clipped); out.fault = fault_; out.target = {}; return out;
    }
    if (apply && out.elapsed < config_.neutral_start) out.applied_code = out.candidate_code;
    // Avoid adding +0: alpha0 and zero-code steps retain signed-zero/base bits.
    if (out.applied_code != 0) out.target.torque = base.torque + config_.quantum * out.applied_code;
    return out;
  }
  double envelope(double elapsed) const {
    if (elapsed <= config_.taper_start || elapsed >= config_.taper_end) return 0;
    if (elapsed < config_.full_start) return .5 * (1 - std::cos(pi *
      (elapsed - config_.taper_start) / (config_.full_start - config_.taper_start)));
    if (elapsed <= config_.full_end) return 1;
    return .5 * (1 + std::cos(pi *
      (elapsed - config_.full_end) / (config_.taper_end - config_.full_end)));
  }

private:
  bool fresh(double now) {
    if (!have_feedback_) { fail(Fault::MissingFeedback); return false; }
    if (!std::isfinite(now) || feedback_.callback_time > now || feedback_.receive_time > now) {
      fail(Fault::FutureFeedback); return false;
    }
    if (now - feedback_.receive_time > config_.feedback_age_limit) {
      fail(Fault::StaleFeedback); return false;
    }
    return true;
  }
  bool valid_base(const Target &b, double elapsed) const {
    for (double x : {b.position, b.velocity, b.kp, b.kd, b.torque})
      if (!std::isfinite(x)) return false;
    if (b.position != 0 || b.kp != 0) return false;
    if (elapsed >= config_.neutral_start)
      return b.velocity == 0 && b.kd == 0 && b.torque == 0;
    if (b.kd != 1.305 || b.velocity > 0 || b.velocity < -.3 || std::abs(b.torque) > .15)
      return false;
    if (elapsed >= .55) return b.velocity == -.3 && b.torque == -.0947990125;
    return true; // Exact ramp bytes belong to the independently hashed base CSV.
  }
  Config config_;
  std::uint64_t identity_{};
  Feedback feedback_{};
  bool have_feedback_{}, started_{}, mode_set_{}, apply_{};
  double start_{}, last_step_{};
  Fault fault_{Fault::None};
};
} // namespace spatial_ripple
