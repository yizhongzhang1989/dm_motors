#pragma once
#include "can_bus/transport.hpp"
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
namespace can_bus {
// This is provenance carried with the exact command, not authorization or a
// device measurement. Authentication still belongs to the driver and router.
struct CommandOrigin {
  bool present{false}, held{false};
  std::string source_id, session_id;
  uint64_t lifecycle{}, sequence{}, accepted_steady{}, valid_until_steady{};
  int64_t source_stamp_ns{};
  std::string publisher_id;
};
struct MitTxContext {
  CommandOrigin origin;
  uint8_t motor_id{};
  double mapping_p{}, mapping_v{}, mapping_t{};
  double position{}, velocity{}, kp{}, kd{}, feedforward{};
  uint64_t feedback_received_steady{}, feedback_count{}, prepared_steady{};
  double feedback_position{}, feedback_absolute_position{}, feedback_velocity{};
  bool absolute_position_valid{false};
};
struct MitContextInspection {
  bool eligible{false};
  const char* reason{"missing context"};
  double decoded_feedforward{}, decoded_full_torque{};
};
// Diagnostic only. It never mutates a frame or changes routing. Bounds are
// supplied by the deployment, not accepted from untrusted message metadata.
// This evaluates decoded P+D+FF at one host feedback sample, not true torque.
inline MitContextInspection inspect_mit_context(const Frame& f,const MitTxContext& c,
  uint64_t now,double full_torque_limit=.8,uint64_t maximum_feedback_age=20000000) {
  auto bad=[](const char* reason){return MitContextInspection{false,reason,0,0};};
  const auto& o=c.origin;
  if(!o.present)return bad("missing context");
  if(o.held || o.source_id.empty() || o.publisher_id.empty() || !o.lifecycle || !o.sequence ||
     !o.accepted_steady || o.accepted_steady>c.prepared_steady ||
     c.prepared_steady>now || now>o.valid_until_steady)return bad("source lifecycle or validity");
  if(!c.feedback_received_steady || !c.feedback_count ||
     c.feedback_received_steady>c.prepared_steady ||
     now-c.feedback_received_steady>maximum_feedback_age || !maximum_feedback_age)
    return bad("feedback time");
  if(!std::isfinite(full_torque_limit) || full_torque_limit<=0)return bad("guard policy");
  for(double x:{c.mapping_p,c.mapping_v,c.mapping_t})
    if(!std::isfinite(x) || x<1e-6 || x>1e6)return bad("mapping");
  for(double x:{c.position,c.velocity,c.kp,c.kd,c.feedforward,c.feedback_position,
      c.feedback_absolute_position,c.feedback_velocity})if(!std::isfinite(x))return bad("nonfinite value");
  if(!c.absolute_position_valid || std::abs(c.feedback_position)>c.mapping_p ||
     std::abs(c.feedback_velocity)>c.mapping_v ||
     (c.kp>0 && std::abs(c.feedback_absolute_position)>c.mapping_p))return bad("feedback coordinate domain");
  if(std::abs(c.position)>c.mapping_p || std::abs(c.velocity)>c.mapping_v ||
     std::abs(c.feedforward)>c.mapping_t || c.kp<0 || c.kp>500 || c.kd<0 || c.kd>5)
    return bad("request range");
  if(!c.motor_id || c.motor_id>15 || f.id!=c.motor_id || f.extended || f.channel || f.length!=8 ||
     f.rtr || f.error || (f.brs&&!f.fd))return bad("MIT route");
  const auto q=[](double x,double lo,double hi,unsigned bits){return uint32_t((x-lo)/(hi-lo)*((1u<<bits)-1));};
  const auto p=q(c.position,-c.mapping_p,c.mapping_p,16),v=q(c.velocity,-c.mapping_v,c.mapping_v,12),
    kp=q(c.kp,0,500,12),kd=q(c.kd,0,5,12),t=q(c.feedforward,-c.mapping_t,c.mapping_t,12);
  const std::array<uint8_t,8> expected{{uint8_t(p>>8),uint8_t(p),uint8_t(v>>4),uint8_t((v<<4)|(kp>>8)),
    uint8_t(kp),uint8_t(kd>>4),uint8_t((kd<<4)|(t>>8)),uint8_t(t)}};
  if(!std::equal(expected.begin(),expected.end(),f.data.begin()) ||
     std::all_of(expected.begin(),expected.begin()+7,[](uint8_t x){return x==255;}))return bad("request/frame mismatch");
  const double pd=-c.mapping_p+p*2*c.mapping_p/65535.,vd=-c.mapping_v+v*2*c.mapping_v/4095.;
  const double ff=-c.mapping_t+t*2*c.mapping_t/4095.;
  const double full=(kp*500./4095.)*(pd-c.feedback_position)+(kd*5./4095.)*(vd-c.feedback_velocity)+ff;
  if(!std::isfinite(full) || std::abs(full)>full_torque_limit)return {false,"full native torque",ff,full};
  return {true,"eligible diagnostic context",ff,full};
}
} // namespace can_bus
