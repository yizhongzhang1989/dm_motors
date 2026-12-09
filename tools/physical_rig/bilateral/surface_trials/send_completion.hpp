#pragma once
#include "can_bus/router.hpp"
#include <stdexcept>
#include <utility>

namespace can_bus {
struct SendCompletion {
  Dispatch dispatch;
  uint64_t started_steady{}, completed_steady{};
};

// Broker-local boundary. Dispatch must come from this router's authenticated
// drain; this is not an alternate ingress/authentication API. Completion means
// synchronous host transport send returned, never CAN ACK or device execution.
// A thrown send can have an ambiguous physical outcome and must fault the bus.
// It produces no success record and its dispatch ID cannot be attempted again.
class SendCompletionBoundary {
 public:
  explicit SendCompletionBoundary(uint64_t epoch):epoch_(epoch) {
    if(!epoch_)throw std::invalid_argument("Send boundary requires an epoch");
  }
  template<class Sender,class Clock>
  SendCompletion transmit(const Dispatch& d,Sender&& sender,Clock&& clock) {
    if(d.epoch!=epoch_ || !d.dispatch_id || d.dispatch_id<=last_attempt_ ||
       d.token.empty() || d.client_name.empty() || d.priority>3 ||
       (d.origin==DispatchOrigin::Submitted ? d.sequence==0 : d.sequence!=0) ||
       (d.origin!=DispatchOrigin::Submitted && d.origin!=DispatchOrigin::Withdrawal &&
        d.origin!=DispatchOrigin::Shutdown))
      throw std::invalid_argument("Invalid or repeated internal dispatch");
    const uint64_t start=clock();
    if(start<d.selected_steady || start<last_clock_)
      throw std::invalid_argument("Send clock precedes selection or prior attempt");
    // Copy/allocate before a physical send. No observer or subscriber is called
    // in the completion path; an observer losing this record cannot undo send.
    SendCompletion result{d,start,0};
    last_attempt_=d.dispatch_id;last_clock_=start;
    std::forward<Sender>(sender)(result.dispatch.frame);
    result.completed_steady=clock();
    if(result.completed_steady<start)
      throw std::runtime_error("Host clock regressed after send; outcome ambiguous");
    last_clock_=result.completed_steady;last_completed_=d.dispatch_id;++completed_count_;
    return result;
  }
  uint64_t last_attempt() const {return last_attempt_;}
  uint64_t last_completed() const {return last_completed_;}
  uint64_t completed_count() const {return completed_count_;}
 private:
  uint64_t epoch_,last_attempt_{},last_completed_{},last_clock_{},completed_count_{};
};
} // namespace can_bus
