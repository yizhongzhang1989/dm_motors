#pragma once
// Bounded diagnostic storage only. No admission, command generation or I/O
// occurs while recording. Serialize only after the existing withdrawal path.
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <ostream>
#include <type_traits>

namespace surface_research::guard_diagnostics {
constexpr double unavailable = std::numeric_limits<double>::quiet_NaN();
enum class Stage { drain, availability, route, lifecycle, feedback, bound, admission };
inline const char* name(Stage s) noexcept {
  switch (s) {
    case Stage::drain: return "drain";
    case Stage::availability: return "availability";
    case Stage::route: return "route";
    case Stage::lifecycle: return "lifecycle";
    case Stage::feedback: return "feedback";
    case Stage::bound: return "bound";
    case Stage::admission: return "admission";
  }
  return "unknown";
}
struct Snapshot {
  Stage stage{Stage::drain};
  std::array<double,5> target{};  // p, v, kp, kd, feedforward, before encoding
  uint64_t next_sequence{}, frame_ns{}, feedback_count{}, expected_epoch{}, observed_epoch{};
  std::array<uint8_t,8> frame{};
  bool preparing{}, probing{}, running_fixed{}, feedback_present{}, state_present{}, bus_present{};
  // For a nonnumeric failure this is the last valid cached frame, NOT the
  // malformed frame that may have set guard_fault in the ingress callback.
  bool numeric_feedback_used{};
  double checked_at{unavailable}, native_p{unavailable}, native_v{unavailable};
  double receive_time{unavailable}, feedback_delivery{unavailable};
  double state_at{unavailable}, bus_at{unavailable};
};
static_assert(std::is_trivially_copyable_v<Snapshot>);

struct Text {
  std::array<char,256> data{};
  bool truncated{};
  void set(const char* text) noexcept {
    data.fill(0); truncated=false;
    if (!text) return;
    std::size_t n=0;
    while (n+1<data.size() && text[n]) {data[n]=text[n]; ++n;}
    truncated=text[n]!=0;
  }
};
struct Record { Snapshot input{}; Text reason{}; bool present{}; };

class Log {
 public:
  Record first_rejection{}, last_deferred{};
  uint64_t deferrals{};
  void reject(const Snapshot& input,const char* reason) noexcept {
    if (first_rejection.present) return;
    first_rejection.input=input; first_rejection.reason.set(reason);
    first_rejection.present=true;
  }
  void defer(const Snapshot& input,const char* reason) noexcept {
    if (first_rejection.present) return;
    last_deferred.input=input; last_deferred.reason.set(reason);
    last_deferred.present=true;
    if (deferrals!=std::numeric_limits<uint64_t>::max()) ++deferrals;
  }
};
static_assert(sizeof(Log)<2048);
static_assert(noexcept(Log{}.reject(Snapshot{},nullptr)));

inline void number(std::ostream& out,double x) {
  if (std::isfinite(x)) out<<x; else out<<"null";
}
inline void string(std::ostream& out,const Text& text) {
  constexpr char digits[]="0123456789abcdef";
  out<<'"';
  for (const unsigned char c:text.data) {
    if (!c) break;
    if (c=='"' || c=='\\') out<<'\\'<<char(c);
    else if (c<32 || c>=127) out<<"\\u00"<<digits[c>>4]<<digits[c&15];
    else out<<char(c);
  }
  out<<'"';
}
// Recompute a rejected numerical bound only after withdrawal, with the exact
// saved inputs and original evaluator. Pending checks used age just below6ms;
// this is explicitly separate from the actual saved feedback age. Exceptions
// leave bound unavailable, never a copied last successful value.
template<class Bound>
void write_record(std::ostream& out,const Record& r,Bound bound) {
  if (!r.present) {out<<"null"; return;}
  const auto& s=r.input;
  const double age=s.checked_at-s.receive_time;
  const bool deferred_age=s.running_fixed && std::isfinite(age) && age>=.006 && age<.008;
  const double evaluated_age=deferred_age?std::nextafter(.006,0.):age;
  double value=unavailable;
  if (s.numeric_feedback_used) {
    try {value=bound(s.target[0],s.target[1],s.target[2],s.target[3],s.target[4],
                    s.native_p,s.native_v,evaluated_age);}
    catch (...) {}  // Diagnostic unavailability does not change run outcome.
  }
  out<<"{\"stage\":\""<<name(s.stage)<<"\",\"reason\":";string(out,r.reason);
  out<<",\"reason_truncated\":"<<(r.reason.truncated?"true":"false")
     <<",\"target\":[";
  for (unsigned i=0;i<5;++i) {if(i)out<<',';number(out,s.target[i]);}
  out<<"],\"next_sequence\":"<<s.next_sequence
     <<",\"preparing\":"<<(s.preparing?"true":"false")
     <<",\"probing\":"<<(s.probing?"true":"false")
     <<",\"running_fixed\":"<<(s.running_fixed?"true":"false")
     <<",\"checked_at\":";number(out,s.checked_at);
  out<<",\"feedback_present\":"<<(s.feedback_present?"true":"false")
     <<",\"numeric_feedback_used\":"<<(s.numeric_feedback_used?"true":"false")
     <<",\"feedback_role\":\""<<(s.numeric_feedback_used?"numeric_guard_input":"last_valid_cache_only")<<'"'
     <<",\"malformed_ingress_frame_captured\":false,\"frame_ns\":";
  if(s.feedback_present)out<<s.frame_ns;else out<<"null";
  out<<",\"frame_hex\":";
  if(s.feedback_present) {
    constexpr char digits[]="0123456789abcdef";out<<'"';
    for (auto v:s.frame) {out<<digits[v>>4]<<digits[v&15];}
    out<<'"';
  } else out<<"null";
  out<<",\"feedback_count\":";if(s.feedback_present)out<<s.feedback_count;else out<<"null";
  out<<",\"native_p\":";number(out,s.native_p);
  out<<",\"native_v\":";number(out,s.native_v);
  out<<",\"receive_time\":";number(out,s.receive_time);
  out<<",\"feedback_delivery\":";number(out,s.feedback_delivery);
  out<<",\"actual_feedback_age\":";number(out,age);
  out<<",\"bound_evaluation_age\":";number(out,s.numeric_feedback_used?evaluated_age:unavailable);
  out<<",\"bound_recomputed_after_withdrawal\":";number(out,value);
  out<<",\"bound_available\":"<<(std::isfinite(value)?"true":"false")
     <<",\"state_present\":"<<(s.state_present?"true":"false")
     <<",\"bus_present\":"<<(s.bus_present?"true":"false")
     <<",\"state_at\":";number(out,s.state_at);
  out<<",\"bus_at\":";number(out,s.bus_at);
  out<<",\"expected_epoch\":"<<s.expected_epoch<<",\"observed_epoch\":";
  if(s.bus_present)out<<s.observed_epoch;else out<<"null";
  out<<'}';
}
template<class Bound>
void write(std::ostream& out,const Log& log,Bound bound) {
  const auto precision=out.precision();out<<std::setprecision(17);
  out<<"{\"schema\":1,\"terminal_serialization_only\":true,\"deferrals\":"<<log.deferrals
     <<",\"first_rejection\":";write_record(out,log.first_rejection,bound);
  out<<",\"last_deferred\":";write_record(out,log.last_deferred,bound);
  out<<'}';out.precision(precision);
}
}  // namespace surface_research::guard_diagnostics
