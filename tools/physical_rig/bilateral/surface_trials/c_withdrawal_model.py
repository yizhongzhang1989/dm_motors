"""One fixed C withdrawal-input contrast; AB control and all physics unchanged."""
from pathlib import Path
from source_priority import replace_once

def install(source):
    rig=Path(source)/'probe/three_motor_rig'
    (rig/'c_withdrawal_codes.hpp').write_bytes(Path(__file__).with_name('c_withdrawal_codes.hpp').read_bytes())
    p=rig/'ordinary_k20_cp82d32_26_profile.hpp'
    old='  auto restored=YAML::Clone(c); restored.remove("known_free_follower_mode"); restored.remove("tx_residual_mode");'
    new='''  if(c["c_withdrawal_phase"]) {
    const int phase=c["c_withdrawal_phase"].as<int>();
    require(phase>=-1 && phase<=1, "Cwithdrawal phases -1/0/1 only");
    require(phase==0 || (c["known_free_follower_mode"].as<int>()==1 &&
      c["tx_residual_mode"].as<int>()==1 && range && s.stiffness==20. && s.contact_input),
      "Cwithdrawal contrast requires frozen A-only residual NOPI K20");
  }
  auto restored=YAML::Clone(c); restored.remove("known_free_follower_mode"); restored.remove("tx_residual_mode"); restored.remove("c_withdrawal_phase");'''
    text=replace_once(p.read_text(),old,new);p.chmod(0o644);p.write_text(text)
    p=rig/'fixture.cpp';text='#include "c_withdrawal_codes.hpp"\n'+p.read_text()
    text=replace_once(text,'    auto c_mit = [&](Tick k, const dm_motor::Frame & frame, PendingCommand::CStage stage) {','''    const int c_withdrawal_phase=c["c_withdrawal_phase"] ? c["c_withdrawal_phase"].as<int>() : 0;
    uint64_t c_withdrawal_sent=0;
    std::ofstream c_withdrawal_trace;
    if(c_withdrawal_phase) {
      c_withdrawal_trace.open(std::string(argv[3])+".c-withdrawal.csv");
      if(!c_withdrawal_trace) throw std::runtime_error("Cannot write Cwithdrawal trace");
      c_withdrawal_trace<<std::setprecision(17)<<"tick,index,phase,encoded_ff\\n";
    }
    auto c_mit = [&](Tick k, const dm_motor::Frame & frame, PendingCommand::CStage stage) {''')
    text=replace_once(text,'''      commands.push_back({k + command_delay, k, k, 2, ++sequences[2],
        {sampled[0], sampled[1]}, frame, 0., 0., PendingCommand::Kind::Mit, stage});''','''      auto outgoing=frame;
      if(stage==PendingCommand::CStage::SourceNeutral) {
        outgoing=surface_research::c_withdrawal_frame(frame,c_withdrawal_phase,c_withdrawal_sent);
        const auto decoded=dm_motor::decode_mit(outgoing,pars[2].motor.mapping);
        if(decoded.kp!=0 || decoded.kd!=0 || std::abs(decoded.t)>.002443)
          throw std::runtime_error("Cwithdrawal fullnative bound failed");
      }
      commands.push_back({k + command_delay, k, k, 2, ++sequences[2],
        {sampled[0], sampled[1]}, outgoing, 0., 0., PendingCommand::Kind::Mit, stage});
      if(stage==PendingCommand::CStage::SourceNeutral) {
        if(c_withdrawal_phase) {
          c_withdrawal_trace<<k<<','<<c_withdrawal_sent<<','<<c_withdrawal_phase<<','
            <<dm_motor::decode_mit(outgoing,pars[2].motor.mapping).t<<'\\n';
          if(!c_withdrawal_trace) throw std::runtime_error("Cwithdrawal trace failed");
        }
        ++c_withdrawal_sent;
      }''')
    p.chmod(0o644);p.write_text(text)

def install_auditor(original,target):
    """Change only the expressly selected withdrawal input, not audit limits."""
    p=Path(original);text=p.read_text()
    text=replace_once(text,'    summary = json.loads((case/\'trace.csv.ac-contact-summary.json\').read_text())','''    phase=config.get('c_withdrawal_phase',0)
    assert phase in (-1,0,1)
    def withdrawal_code(index):
        positive=phase and ((phase==1)!=(index%2==1))
        return '7fff7ff000000800' if positive else ZERO
    summary = json.loads((case/'trace.csv.ac-contact-summary.json').read_text())''')
    text=replace_once(text,"    zero_rows = [r for r in crows if int(r['send_tick']) >= go_tick and r['command_hex'] == ZERO]",'''    zero_rows = [r for r in crows if int(r['send_tick'])>=end_tick and
        not r['command_hex'].startswith('ffffffffffffff') and not is_query(r['command_hex'],3)]
    assert zero_rows and zero_rows[0]['command_hex']==withdrawal_code(0)''')
    text=replace_once(text,'    count = 0\n    for row in crows:','    count = 0\n    withdrawal_count=0\n    for row in crows:')
    text=replace_once(text,"        if cutoff_tick <= tick < int(cfd[0]['send_tick']):\n            assert row['command_hex'] == ZERO",'''        if cutoff_tick <= tick < int(cfd[0]['send_tick']):
            assert tick==cutoff_tick+64*withdrawal_count
            assert row['command_hex']==withdrawal_code(withdrawal_count)
            withdrawal_count+=1
        if tick>int(cfd[0]['send_tick']):assert is_query(row['command_hex'],3)''')
    text=replace_once(text,'    assert count == 13000','    assert count == 13000 and withdrawal_count==51')
    text=replace_once(text,'        first_zero=zero,C_fd=fd,C_off_observed=off,AB_stop=stop,raw_peaks=peak,',
        '''        first_zero=zero,C_fd=fd,C_off_observed=off,AB_stop=stop,raw_peaks=peak,
        withdrawal_phase=phase,withdrawal_packets=withdrawal_count,
        first_zero_semantics='First fixed withdrawal frame; phase0 old floor neutral, +/-1 adjacent FF alternation. Not production source-NEUTRAL or physical zero torque.', ''')
    Path(target).open('x').write(text)
