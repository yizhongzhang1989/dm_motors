#pragma once
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace dm_motor {
// Opt-in arbitration, independent of the existing non-exclusive keepalives.
// The node owns synchronization and generates fresh random tokens. Tokens are
// cooperative process capabilities, not authentication for an untrusted ROS network.
class ExclusiveControl {
public:
  static constexpr unsigned request_kind = 14;
  enum Operation : unsigned { Claim=1, Renew=2, Release=3, Delegate=4, Takeover=5 };
  explicit ExclusiveControl(bool required=false) : required_(required) {}
  bool required() const { return required_; }
  const std::string& owner() const { return owner_; }
  double remaining(double now) const { return live(now) ? deadline_-now : 0.; }
  unsigned long long revision() const { return revision_; }
  void claim(const std::string& owner, const std::string& nonce, double duration, double now) {
    validate_time(now); validate_duration(duration); validate_name(owner); validate_nonce(nonce);
    if (!root_.empty()) throw std::runtime_error("Exclusive owner must explicitly release before a new claim");
    required_=true; owner_=owner; root_=nonce; deadline_=now+duration;
    stopped_on_expiry_=false; revoke_writer();
  }
  void authorize_root(const std::string& client, const std::string& token,
      double now, bool allow_expired=false) const {
    validate_time(now);
    if (!required_) return;
    if (root_.empty() || client!=owner_ || token!=root_ || (!allow_expired && !live(now)))
      throw std::runtime_error("Exclusive control requires the current live owner capability");
  }
  void authorize_target(const std::string& client, const std::string& token, double now) const {
    validate_time(now);
    if (!required_) return;
    if (!live(now) || writer_.empty() || client!=writer_ || token!=writer_token_)
      throw std::runtime_error("Target rejected by exclusive writer fence");
  }
  void renew(const std::string& client,const std::string& token,double duration,double now) {
    require_claimed(); authorize_root(client,token,now); validate_duration(duration);
    deadline_=now+duration;
  }
  void delegate(const std::string& client,const std::string& token,
      const std::string& writer,const std::string& nonce,double now) {
    require_claimed(); authorize_root(client,token,now); validate_name(writer); validate_nonce(nonce);
    if (nonce==root_ || nonce==writer_token_) throw std::invalid_argument("Writer capability must be fresh and distinct");
    writer_=writer; writer_token_=nonce; ++revision_;
  }
  void release(const std::string& client,const std::string& token,double now) {
    require_claimed(); authorize_root(client,token,now,true);
    revoke_writer(); owner_.clear(); root_.clear(); deadline_=0; stopped_on_expiry_=false;
    // Returning to legacy acceptance would let delayed old publishers resume.
    // Once opted in, this driver stays fenced until another explicit claim.
  }
  void revoke_writer() { writer_.clear(); writer_token_.clear(); ++revision_; }
  bool expire(double now) {
    validate_time(now);
    if (!root_.empty() && now>=deadline_ && !stopped_on_expiry_) {
      revoke_writer(); stopped_on_expiry_=true; return true;
    }
    return false;
  }
private:
  static void validate_time(double value) {
    if (!std::isfinite(value) || value<0) throw std::invalid_argument("Finite monotonic clock required");
  }
  static void validate_duration(double value) {
    if (!std::isfinite(value) || value<.02 || value>5)
      throw std::invalid_argument("Exclusive owner duration must be20ms..5s");
  }
  static void validate_name(const std::string& value) {
    if (value.empty() || value.size()>128) throw std::invalid_argument("Exclusive identity must be1..128characters");
  }
  static void validate_nonce(const std::string& value) {
    if (value.size()!=64) throw std::invalid_argument("Driver-generated256-bit capability required");
  }
  void require_claimed() const {
    if (root_.empty()) throw std::runtime_error("No exclusive owner claimed");
  }
  bool live(double now) const { return !root_.empty() && !stopped_on_expiry_ && now<deadline_; }
  bool required_{false},stopped_on_expiry_{false};
  std::string owner_,root_,writer_,writer_token_;
  double deadline_{0};
  unsigned long long revision_{0};
};
}  // namespace dm_motor
