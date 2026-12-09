#pragma once
#include "can_bus/mit_tx_context.hpp"
#include "can_bus/msg/mit_tx_context.hpp"
namespace can_bus {
inline MitTxContext decode_context(const msg::MitTxContext& m) {
  MitTxContext c;
  c.origin.present=m.present;
  c.origin.held=m.held;
  c.origin.source_id=m.source_id;
  c.origin.session_id=m.session_id;
  c.origin.lifecycle=m.lifecycle;
  c.origin.sequence=m.source_sequence;
  c.origin.accepted_steady=m.accepted_steady;
  c.origin.valid_until_steady=m.valid_until_steady;
  c.origin.source_stamp_ns=m.source_stamp_ns;
  c.motor_id=m.motor_id;
  c.mapping_p=m.mapping_p;
  c.mapping_v=m.mapping_v;
  c.mapping_t=m.mapping_t;
  c.position=m.position;
  c.velocity=m.velocity;
  c.kp=m.kp;
  c.kd=m.kd;
  c.feedforward=m.feedforward;
  c.feedback_received_steady=m.feedback_received_steady;
  c.feedback_count=m.feedback_count;
  c.prepared_steady=m.prepared_steady;
  c.feedback_position=m.feedback_position;
  c.feedback_absolute_position=m.feedback_absolute_position;
  c.feedback_velocity=m.feedback_velocity;
  c.absolute_position_valid=m.absolute_position_valid;
  c.origin.publisher_id=m.publisher_id;
  return c;
}
inline msg::MitTxContext encode_context(const MitTxContext& c) {
  msg::MitTxContext m;
  m.present=c.origin.present;
  m.held=c.origin.held;
  m.source_id=c.origin.source_id;
  m.session_id=c.origin.session_id;
  m.lifecycle=c.origin.lifecycle;
  m.source_sequence=c.origin.sequence;
  m.accepted_steady=c.origin.accepted_steady;
  m.valid_until_steady=c.origin.valid_until_steady;
  m.source_stamp_ns=c.origin.source_stamp_ns;
  m.motor_id=c.motor_id;
  m.mapping_p=c.mapping_p;
  m.mapping_v=c.mapping_v;
  m.mapping_t=c.mapping_t;
  m.position=c.position;
  m.velocity=c.velocity;
  m.kp=c.kp;
  m.kd=c.kd;
  m.feedforward=c.feedforward;
  m.feedback_received_steady=c.feedback_received_steady;
  m.feedback_count=c.feedback_count;
  m.prepared_steady=c.prepared_steady;
  m.feedback_position=c.feedback_position;
  m.feedback_absolute_position=c.feedback_absolute_position;
  m.feedback_velocity=c.feedback_velocity;
  m.absolute_position_valid=c.absolute_position_valid;
  m.publisher_id=c.origin.publisher_id;
  return m;
}
}
