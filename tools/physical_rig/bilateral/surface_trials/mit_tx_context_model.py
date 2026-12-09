"""Carry MIT request provenance without changing frames, routing or controls.
Requires independent session263 broker and session246 driver source copies.
"""
from pathlib import Path
from inactive_spring_memory_model import replace_once

def edit(path,old,new):
    p=Path(path);s=replace_once(p.read_text(),old,new);p.chmod(0o644);p.write_text(s)

def install(broker,driver):
    b=Path(broker);d=Path(driver);t=Path(__file__).parent
    for n in ['mit_tx_context.hpp','mit_tx_context_ros.hpp']:
        (b/'include/can_bus'/n).write_bytes((t/n).read_bytes())
    (b/'msg/MitTxContext.msg').write_bytes((t/'MitTxContext.msg').read_bytes())
    for n in ['TxFrame.msg','TxCompletion.msg']:
        p=b/'msg'/n;p.chmod(0o644);p.write_text(p.read_text()+'can_bus/MitTxContext context\n')
    edit(b/'CMakeLists.txt','"msg/TxCompletion.msg"','"msg/TxCompletion.msg" "msg/MitTxContext.msg"')
    h=b/'include/can_bus/router.hpp'
    edit(h,'#pragma once','#pragma once\n#include "can_bus/mit_tx_context.hpp"')
    edit(h,'    uint64_t sequence{0}, sent_steady{0};','    uint64_t sequence{0}, sent_steady{0};\n    MitTxContext context{};')
    edit(h,'  uint64_t dispatch_id{0}, selected_steady{0}, expires_steady{0};','  uint64_t dispatch_id{0}, selected_steady{0}, expires_steady{0};\n  MitTxContext context{};')
    edit(h,'const Frame &, double, bool active = false, uint64_t sent_steady = 0);','const Frame &, double, bool active = false, uint64_t sent_steady = 0,\n    const MitTxContext & context = {});')
    cpp=b/'src/router.cpp'
    edit(cpp,'d.sequence=p.sequence;d.sent_steady=p.sent_steady;d.priority=p.priority;d.active=p.active;','d.sequence=p.sequence;d.sent_steady=p.sent_steady;d.priority=p.priority;d.active=p.active;d.context=p.context;')
    edit(cpp,'double ttl, uint8_t priority, const Frame & f, double now, bool active, uint64_t sent_steady)','double ttl, uint8_t priority, const Frame & f, double now, bool active, uint64_t sent_steady,\n  const MitTxContext & context)')
    edit(cpp,'c.pending.push_back({f, now + ttl, priority, active, seq, sent_steady});','c.pending.push_back({f, now + ttl, priority, active, seq, sent_steady, context});')
    cpp=b/'src/bus_node.cpp'
    edit(cpp,'#include "can_bus/send_completion.hpp"','#include "can_bus/send_completion.hpp"\n#include "can_bus/mit_tx_context_ros.hpp"')
    edit(cpp,'message.send_completed_steady=completion.completed_steady;message.frame=observed;','message.send_completed_steady=completion.completed_steady;message.frame=observed;\n    message.context=can_bus::encode_context(selected.context);')
    edit(cpp,'m->priority, f, can_bus::steady_seconds(), m->active, m->sent_steady);','m->priority, f, can_bus::steady_seconds(), m->active, m->sent_steady, can_bus::decode_context(m->context));')
    h=d/'include/dm_motor_control/core.hpp'
    edit(h,'#include "can_bus/transport.hpp"','#include "can_bus/transport.hpp"\n#include "can_bus/mit_tx_context.hpp"')
    edit(h,'  uint64_t received_steady{0};','  uint64_t received_steady{0};\n  can_bus::MitTxContext tx_context{};')
    edit(d/'include/dm_motor_control/runtime.hpp','    current_ratio{0};','    current_ratio{0};\n  can_bus::CommandOrigin provenance{};')
    cpp=d/'src/runtime.cpp'
    edit(cpp,'    return mit_frame(id, c, mapping);','''    auto frame=mit_frame(id, c, mapping);
    if(t.provenance.present) {
      auto& x=frame.tx_context;x.origin=t.provenance;x.motor_id=id;
      x.mapping_p=mapping.p;x.mapping_v=mapping.v;x.mapping_t=mapping.t;
      x.position=t.position;x.velocity=t.velocity;x.kp=t.kp;x.kd=t.kd;x.feedforward=t.torque;
    }
    return frame;''')
    edit(cpp,'    Target target;\n    double last_feedback','    Target target;\n    uint64_t context_feedback_received_steady{0};\n    double last_feedback')
    edit(cpp,'m.state.feedback = *fb; m.last_feedback = std::min(now, received); ++m.state.feedback_count;','m.state.feedback = *fb; m.last_feedback = std::min(now, received); ++m.state.feedback_count;\n      m.context_feedback_received_steady=f.received_steady;')
    edit(cpp,'        b.transport->send(target_frame(b.configs[i].id, m.target, m.state.mapping, b.configs[i].limits));','''        auto frame=target_frame(b.configs[i].id, m.target, m.state.mapping, b.configs[i].limits);
        if(frame.tx_context.origin.present) {
          auto& x=frame.tx_context;x.feedback_received_steady=m.context_feedback_received_steady;
          x.feedback_count=m.state.feedback_count;x.prepared_steady=static_cast<uint64_t>(now*1e9);
          x.feedback_position=m.state.feedback.p;x.feedback_absolute_position=m.state.absolute_position;
          x.feedback_velocity=m.state.feedback.v;x.absolute_position_valid=m.state.absolute_position_valid;
        }
        b.transport->send(frame);''')
    cpp=d/'src/can_transport.cpp'
    edit(cpp,'#include "can_bus/msg/tx_frame.hpp"','#include "can_bus/msg/tx_frame.hpp"\n#include "can_bus/mit_tx_context_ros.hpp"')
    edit(cpp,'    m.frame = encode(f); m.frame.header.stamp = node->now(); tx->publish(m);','    m.frame = encode(f); m.frame.header.stamp = node->now();\n    m.context=can_bus::encode_context(f.tx_context);tx->publish(m);')
    cpp=d/'src/motor_node.cpp'
    edit(cpp,'  uint64_t sequence{0}, rejected{0};','  uint64_t sequence{0}, rejected{0};\n  uint64_t command_lifecycle{1};')
    edit(cpp,'    axis.sequence = 0;','    ++axis.command_lifecycle;\n    axis.sequence = 0;')
    edit(cpp,'    const auto target = from_message(msg.target);\n    if (!axis.manual_drag_source.empty()) {','    auto target = from_message(msg.target);\n    if (!axis.manual_drag_source.empty()) {')
    edit(cpp,'    submit(axis, target, time);\n    end_task(axis, false, "Superseded by a newer manual target");','''    // Metadata belongs to this accepted request, and is copied by native_target.
    // It does not authorize corrections or change any existing control decision.
    const std::string context_source=msg.client_id.empty() ? source : msg.client_id;
    const std::string context_session=held ? msg.token : "";
    const uint64_t lifecycle=axis.command_lifecycle+
      (axis.active_source!=context_source || axis.active_session!=context_session ||
       axis.active.provenance.publisher_id!=source ? 1 : 0);
    if(target.mode==Mode::Mit) {
      auto& o=target.provenance;o.present=true;o.held=held;o.source_id=context_source;
      o.session_id=context_session;o.publisher_id=source;o.lifecycle=lifecycle;o.sequence=msg.sequence;
      o.source_stamp_ns=stamp.nanoseconds();o.accepted_steady=static_cast<uint64_t>(time*1e9);
      o.valid_until_steady=static_cast<uint64_t>((held ? session_deadline(axis,msg.token) :
        time+std::max(0.0,msg.valid_for-std::max(0.0,age)))*1e9);
    }
    submit(axis, target, time);
    axis.command_lifecycle=lifecycle;
    end_task(axis, false, "Superseded by a newer manual target");''')
