"""Offline dispatch-only quantization contrast; frozen known-free NOPI controller."""
from pathlib import Path
from source_priority import replace_once

def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    (rig/'tx_residual_quantizer.hpp').write_bytes(Path(__file__).with_name('tx_residual_quantizer.hpp').read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp'
    text=replace_once(p.read_text(),'  auto restored=YAML::Clone(c); restored.remove("known_free_follower_mode");','''  if(c["tx_residual_mode"]) {
    const int mode=c["tx_residual_mode"].as<int>();
    require(mode>=0 && mode<=2, "TX residual mode off/A/AB only");
    require(mode==0 || (c["known_free_follower_mode"].as<int>()==1 && range &&
      s.stiffness==20. && s.contact_input && c["native_local_lowpass_damping"].as<bool>()),
      "TX residual contrast requires bound known-free NOPI K20 input");
  }
  auto restored=YAML::Clone(c); restored.remove("known_free_follower_mode"); restored.remove("tx_residual_mode");''')
    p.chmod(0o644);p.write_text(text)
    p=rig/'fixture.cpp';text='#include "tx_residual_quantizer.hpp"\n'+p.read_text()
    text=replace_once(text,'    std::ofstream known_free_trace;','''    const int tx_residual_mode=c["tx_residual_mode"] ? c["tx_residual_mode"].as<int>() : 0;
    std::array<surface_research::TxResidualQuantizer,2> tx_residual;
    std::ofstream tx_trace;
    if(tx_residual_mode) {
      tx_trace.open(std::string(argv[3])+".tx-residual.csv");
      if(!tx_trace) throw std::runtime_error("Cannot write TX residual trace");
      tx_trace<<std::setprecision(17)<<"tick,axis,controller_tick,generation,requested_ff,decoded_ff,code,residual_before,hold_duration,native_estimate,kind\\n";
    }
    std::ofstream known_free_trace;''')
    text=replace_once(text,'      slave_progress_hold.reset(); known_free_follower.reset();','''      for(std::size_t i=0;i<2;++i) {
        if(tx_residual[i].active()) {
          const double residual=tx_residual[i].withdraw(k*dt);
          tx_trace<<k<<','<<i+1<<",-1,"<<tx_residual[i].generation()
            <<",0,0,-1,"<<residual<<",0,0,withdraw\\n";
        }
      }
      slave_progress_hold.reset(); known_free_follower.reset();''')
    anchor='''          const auto frame = i < 2 ? bench_control::wire(i + 1, targets[i], limits[i]) :
            dm_motor::mit_frame(i + 1, targets[i], pars[i].motor.mapping);
          commands.push_back({k + command_delay, k, target_control[i], i, ++sequences[i],
            target_sources[i], frame, target_friction[i], target_coupling[i]});'''
    text=replace_once(text,anchor,'''          auto frame = i < 2 ? bench_control::wire(i + 1, targets[i], limits[i]) :
            dm_motor::mit_frame(i + 1, targets[i], pars[i].motor.mapping);
          std::optional<surface_research::TxResidualQuantizer::Proposal> tx_proposal;
          double tx_estimate=0.;
          if(i<2 && tx_residual_mode && (i==0 || tx_residual_mode==2) && targets[i].kd>0.) {
            try {
              tx_proposal=tx_residual[i].propose(now,limits[i].direction*targets[i].t);
              frame.data[6]=(frame.data[6]&0xf0)|unsigned(tx_proposal->code>>8);
              frame.data[7]=unsigned(tx_proposal->code&255);
              const auto decoded=dm_motor::decode_mit(frame,limits[i].mapping);
              tx_estimate=decoded.kp*(decoded.p-native_position[i])+
                decoded.kd*(decoded.v-latest[i].velocity)+decoded.t;
              if(!std::isfinite(tx_estimate) || std::abs(tx_estimate)>.8) {
                probe_fail(k,"TX_full_native_estimate",i,tx_estimate,.8);continue;
              }
            } catch(const std::exception&) {
              probe_fail(k,"TX_residual_rejected",i,0.,0.);continue;
            }
          }
          commands.push_back({k + command_delay, k, target_control[i], i, ++sequences[i],
            target_sources[i], frame, target_friction[i], target_coupling[i]});
          if(tx_proposal) {
            // This model's queue records an actual sent frame. Its original
            // fixed transport delay preserves these hold intervals. STOP does
            // not erase frames already in flight; no controller-time ledger.
            const auto& p=*tx_proposal;tx_residual[i].commit(p);
            tx_trace<<k<<','<<i+1<<','<<target_control[i]<<','<<p.generation<<','
              <<p.requested<<','<<p.decoded<<','<<p.code<<','<<p.residual_before<<','
              <<p.hold_duration<<','<<tx_estimate<<",send\\n";
            if(!tx_trace) throw std::runtime_error("TX residual trace failed");
          }''')
    p.chmod(0o644);p.write_text(text)
