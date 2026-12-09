"""Private fixed K500 node copy; bin observer only changes spring positions."""
from pathlib import Path
from source_priority import replace_once


def install(source):
    source=Path(source);include=source/'include/dm_motor_bilateral_control'
    for name in('bin_consistent_position.hpp','bin_position_trace.hpp'):
        (include/name).write_bytes(Path(__file__).with_name(name).read_bytes())
    p=include/'ordinary_k20_research_profile.hpp';s=p.read_text()
    s=replace_once(s,'inline bool zero_start_selected(const std::string & p) {return p==zero_start_profile || p==cross_velocity_profile;}',
        '''inline constexpr const char * bin_position_profile = "surface_bin_position_v3";
inline bool cross_velocity_selected(const std::string & p) {return p==cross_velocity_profile || p==bin_position_profile;}
inline bool zero_start_selected(const std::string & p) {return p==zero_start_profile || cross_velocity_selected(p);}''')
    s=replace_once(s,'  const bool cross_velocity = profile==cross_velocity_profile;',
        '''  const bool cross_velocity = cross_velocity_selected(profile);
  if(profile==bin_position_profile && (settings.stiffness!=500. || settings.local_damping!=.65 || settings.coupling_damping!=.3))
    throw std::invalid_argument("Bin position research profile requires fixed K500/B.65/D.3");''')
    p.chmod(0o644);p.write_text(s)
    p=source/'src/bilateral_control_node.cpp';s=p.read_text()
    s=replace_once(s,'#include "dm_motor_bilateral_control/zero_start_spring.hpp"',
        '#include "dm_motor_bilateral_control/zero_start_spring.hpp"\n#include "dm_motor_bilateral_control/bin_consistent_position.hpp"\n#include "dm_motor_bilateral_control/bin_position_trace.hpp"')
    s=replace_once(s,'settings_.research_cross_velocity_only = research_profile_==ordinary_k20_research::cross_velocity_profile;',
        'settings_.research_cross_velocity_only = ordinary_k20_research::cross_velocity_selected(research_profile_);')
    s=replace_once(s,'      timing_trace_ = std::make_unique<TimingTrace>(timing_file, static_cast<size_t>(timing_capacity));',
        '''      timing_trace_ = std::make_unique<TimingTrace>(timing_file, static_cast<size_t>(timing_capacity));
      if(research_profile_==ordinary_k20_research::bin_position_profile) {
        bin_trace_=std::make_unique<surface_research::BinPositionTrace>(timing_file+".bin-position.csv",static_cast<size_t>(timing_capacity));
      }''')
    s=replace_once(s,'  bool flush_timing_trace() {return !timing_trace_ || timing_trace_->flush();}',
        '''  bool flush_timing_trace() {
    const bool timing=!timing_trace_ || timing_trace_->flush();
    const bool bin=!bin_trace_ || bin_trace_->flush();return timing && bin;
  }''')
    assert s.count('pairs_.reset();')==1 and s.count('pairs_.reset(time);')==3
    s=s.replace('pairs_.reset();','reset_pairs();').replace('pairs_.reset(time);','reset_pairs(time);')
    s=replace_once(s,'  void reset_compensation()', '''  void reset_pairs(double after=0.)
  {
    pairs_.reset(after);
    if(research_profile_==ordinary_k20_research::bin_position_profile) {
      bin_pairs_.reset(after);bin_after_=after;for(auto & observer:bin_positions_) {observer.reset();}
      ++bin_epoch_;
      if(bin_trace_) {
        surface_research::BinPositionTrace::Record row;row.epoch=bin_epoch_;row.phase=phase_;
        row.host_time=dm_motor::steady_seconds();row.time=after;bin_trace_->record(row);
      }
    }
  }

  void reset_compensation()''')
    s=replace_once(s,'    const auto & state = *axis.state;\n    if (settings_.extra_viscous[i] > 0',
        '''    const auto & state = *axis.state;
    if(research_profile_==ordinary_k20_research::bin_position_profile &&
      (state.pmax!=12.5 || state.vmax!=50. || state.direction!=1. || state.software_offset!=0.)) {
      throw std::runtime_error("Bin position requires original pmax12.5/vmax50/direction+1/offset0 mapping");
    }
    if (settings_.extra_viscous[i] > 0''')
    marker='''      if (timing_trace_ && (active() || phase_ == State::STOPPING)) {'''
    s=replace_once(s,marker,
        '''      // Preserve original raw/latest/native updates before derived state.
      // The estimator is needed only after the existing enabled-pair fence.
      // Disabled discovery may legitimately have long feedback gaps.
      if(research_profile_==ordinary_k20_research::bin_position_profile && enabled_pair_after_>0. &&
        (phase_==State::ENABLING || phase_==State::ACTIVE) && sample.time>bin_after_) {
        try {
        auto observer=bin_positions_[i];auto selected=sample;
        const double velocity=control_velocity(i,sample.velocity);
        selected.position=observer.update(sample.time,sample.position,velocity);
        bin_pairs_.push(i,selected);bin_positions_[i]=observer;
        if(bin_trace_) {
          surface_research::BinPositionTrace::Record row;row.event=1;row.epoch=bin_epoch_;row.axis=i+1;row.phase=phase_;
          row.host_time=time;row.time=sample.time;row.position=sample.position;row.velocity=velocity;
          row.estimated=selected.position;row.sequence=sample.sequence;bin_trace_->record(row);
        }
        } catch(const std::exception & error) {
          begin_stop(std::string("Bin position observation failed: ")+error.what());return;
        }
      }
''' + marker)
    s=replace_once(s,'    return synchronized;\n  }\n  void request(',
        '''    // START validates the original disabled raw pair before attaching.
    // Derived positions become mandatory for every ACTIVE spring evaluation.
    if(research_profile_==ordinary_k20_research::bin_position_profile && phase_==State::ACTIVE) {
      const auto selected=bin_pairs_.common_time_positions(time,settings_.feedback_age,
        std::min(settings_.feedback_age,4.0/rate_));
      if(!selected || selected->time!=synchronized->time || selected->bracket_gap!=synchronized->bracket_gap ||
        selected->latest_age!=synchronized->latest_age) {
        throw std::runtime_error("Bin position spring lacks identical accepted feedback timing");
      }
      synchronized->position=selected->position;
    }
    return synchronized;
  }
  void request(''')
    s=replace_once(s,'  FeedbackPairs pairs_;',
        '''  FeedbackPairs pairs_,bin_pairs_;
  std::array<surface_research::BinConsistentPosition,2> bin_positions_;
  uint64_t bin_epoch_{0};
  double bin_after_{0.};
  std::unique_ptr<surface_research::BinPositionTrace> bin_trace_;''')
    p.chmod(0o644);p.write_text(s)
