"""Install local FF residual send-return settlement in a private264broker copy."""
from pathlib import Path
from inactive_spring_memory_model import replace_once

def edit(path,old,new):
 p=Path(path);s=replace_once(p.read_text(),old,new);p.chmod(0o644);p.write_text(s)

def install(broker,driver):
 b=Path(broker);t=Path(__file__).parent
 (b/'include/can_bus/ff_send_boundary.hpp').write_bytes((t/'ff_send_boundary.hpp').read_bytes())
 h=b/'include/can_bus/send_completion.hpp'
 edit(h,'  SendCompletion transmit(const Dispatch& d,Sender&& sender,Clock&& clock) {','''  SendCompletion transmit(const Dispatch& d,Sender&& sender,Clock&& clock) {
    return transmit_prepared(d,[](const Dispatch& value,uint64_t){return value;},
      std::forward<Sender>(sender),std::forward<Clock>(clock));
  }
  // Trusted broker-local preparation runs after clock validation but before
  // attempt/send. It may change bytes only; it must not commit control state.
  template<class Preparer,class Sender,class Clock>
  SendCompletion transmit_prepared(const Dispatch& d,Preparer&& prepare,Sender&& sender,Clock&& clock) {''')
 edit(h,'    SendCompletion result{d,start,0};','    SendCompletion result{std::forward<Preparer>(prepare)(d,start),start,0};')
 fields=[('uint8','mode'),('uint8','fault'),('bool','source_reset'),('uint16','lower_code'),('uint16','selected_code')]
 fields +=[(typ,k)for typ,ks in [('uint64','generation prepared_steady prior_completed_steady hold_ns'),('float64','requested decoded preview_residual residual discarded full_native')]for k in ks.split()]
 (b/'msg/FfResidual.msg').write_text('# Host send-return residual accounting; not physical impulse or device acknowledgement.\n'+'\n'.join(typ+' '+k for typ,k in fields)+'\n')
 p=b/'msg/TxCompletion.msg';p.chmod(0o644);p.write_text(p.read_text()+'can_bus/FfResidual residual\n')
 edit(b/'CMakeLists.txt','"msg/MitTxContext.msg"','"msg/MitTxContext.msg" "msg/FfResidual.msg"')
 cpp=b/'src/bus_node.cpp'
 edit(cpp,'#include "can_bus/send_completion.hpp"','#include "can_bus/ff_send_boundary.hpp"')
 edit(cpp,'can_bus::SendCompletionBoundary completion_boundary_;','can_bus::FfSendBoundary completion_boundary_;')
 edit(cpp,'completion_boundary_(router_.epoch)','completion_boundary_(router_.epoch, declare_parameter<int64_t>("ff_residual_axis",0))')
 edit(cpp,'    const auto completion=completion_boundary_.transmit(selected,','    const auto outcome=completion_boundary_.transmit(selected,')
 edit(cpp,'    ++tx_;\n    observe(tx_observed_,observed);','    const auto& completion=outcome.completion;\n    ++tx_;\n    observe(tx_observed_,observed);')
 edit(cpp,'    observe(completed_tx_,message);',''.join('    message.residual.'+k+'=outcome.residual.'+k+';\n'for _,k in fields)+'''    observe(completed_tx_,message);
    if(outcome.residual.fault)throw std::runtime_error("FF completion late/bounded accounting fault after successful send");''')

 # Remote command context is stamped when its exact frame is queued, after RX
 # processing. The original control-cycle reference is not an event timestamp.
 edit(Path(driver)/'src/can_transport.cpp',
   '  impl_->outgoing.emplace_back(wire_frame, can_bus::steady_seconds());',
   '  if(wire_frame.tx_context.origin.present)wire_frame.tx_context.prepared_steady=\n'
   '    static_cast<uint64_t>(can_bus::steady_seconds()*1e9);\n'
   '  impl_->outgoing.emplace_back(wire_frame, can_bus::steady_seconds());')
