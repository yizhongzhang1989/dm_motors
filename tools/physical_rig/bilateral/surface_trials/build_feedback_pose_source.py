"""One isolated feedback-pose source overlay. Does not compile or access ROS."""
from pathlib import Path
import shutil
from build_unloaded_runtime import reference as ref
from prepare_unloaded_profile import put
from build_bounded_unloaded_return_source import replace_one as replace


def prepare(original,output):
    original,output=Path(original),Path(output)
    if output.exists(): raise ValueError('New candidate directory required')
    output.mkdir()
    for name in ('source','common'): shutil.copytree(original/name,output/name)
    source=output/'source';root=Path(__file__).parent
    names=['feedback_pose_preparation.hpp','feedback_pose_raw.hpp',
           'test_feedback_pose_preparation.cpp','replay_feedback_pose_preparation.cpp','test_feedback_pose_source.cpp']
    for name in names: shutil.copyfile(root/name,source/name)
    path=source/'plan_stream.cpp';text=path.read_text()
    text=replace(text,'#include "bounded_unloaded_return_plan.hpp"',
        '#include "bounded_unloaded_return_plan.hpp"\n#include "feedback_pose_preparation.hpp"\n#include "feedback_pose_raw.hpp"')
    text=replace(text,'struct Options {','namespace pose=surface_research::feedback_pose;\nstruct PoseComplete {pose::Proposal proposal;};\nstruct PoseTraceRow {char kind;pose::Sample sample;double time,go,a,c,reference;};\nstruct Options {')
    text=replace(text,'  bool fixed_c_endpoint{}, physical_fixed_c_endpoint{}, bounded_unloaded_return{};',
        '''  bool fixed_c_endpoint{}, physical_fixed_c_endpoint{}, bounded_unloaded_return{}, feedback_pose_preparation{};
  std::string pose_a_token,pose_trace;
  double pose_original_a{std::numeric_limits<double>::quiet_NaN()},pose_original_c{std::numeric_limits<double>::quiet_NaN()};''')
    text=replace(text,'    else if (key == "--guard-token")', '''    else if(key=="--feedback-pose-preparation") {
      if(value!="0"&&value!="1")throw std::runtime_error("Pose flag requires0/1");
      out.feedback_pose_preparation=value=="1";
    }
    else if(key=="--pose-a-token")out.pose_a_token=value;
    else if(key=="--pose-trace")out.pose_trace=value;
    else if(key=="--pose-original-a")out.pose_original_a=rig_plan::number(value);
    else if(key=="--pose-original-c")out.pose_original_c=rig_plan::number(value);
    else if (key == "--guard-token")''')
    text=replace(text,'  return out;\n}\nstruct Axis', '''  const bool any_pose=out.feedback_pose_preparation||!out.pose_a_token.empty()||!out.pose_trace.empty()||
    std::isfinite(out.pose_original_a)||std::isfinite(out.pose_original_c);
  if(any_pose) {
    if(!out.feedback_pose_preparation||!out.fixed_c_endpoint||out.bounded_unloaded_return||out.pose_a_token.empty()||
       out.pose_a_token==out.guard_token||out.pose_trace.empty()||!std::isfinite(out.pose_original_a)||
       !std::isfinite(out.pose_original_c)||std::abs(out.pose_original_a)>12.5||std::abs(out.pose_original_c)>12.5)
      throw std::runtime_error("Exact independent pose preparation binding required");
    const auto path=std::filesystem::absolute(out.pose_trace).lexically_normal();
    if(std::filesystem::exists(path)||path==std::filesystem::absolute(out.commands).lexically_normal()||
       path==std::filesystem::absolute(out.summary).lexically_normal())throw std::runtime_error("Pose trace output collision");
  }
  return out;
}
void validate_pose_plan(const rig_plan::Plan& plan) {
  if(plan.duration!=7.||plan.axes.size()!=1||!plan.axes.count(3)||plan.axes.at(3).size()!=3501)
    throw std::runtime_error("Pose preparation requires exact C-only7s500Hz plan");
  const auto& rows=plan.axes.at(3);const double origin=rows.front().target.position;
  if(std::abs(origin-pose::center(pose::nearest(origin)))>1e-10)throw std::runtime_error("Pose initial native midpoint");
  for(size_t i=0;i<rows.size();++i) {
    const auto& k=rows[i];const auto& t=k.target;
    if(k.time!=i/500.||t.position!=origin||t.velocity!=0||t.torque!=0||t.kp!=pose::gain(82,500)||t.kd!=pose::gain(2457,5))
      throw std::runtime_error("Pose preparation placeholder plan mismatch");
  }
}
struct Axis''')
    anchor='  double feedback_drain_duration=0.,feedback_drain_max=0.;'
    text=replace(text,anchor,anchor+'''
  pose::Observation pose_observations;
  std::unique_ptr<pose::Controller> pose_control;
  std::optional<pose::Proposal> pose_pending;
  State::ConstSharedPtr pose_a_state,pose_b_state;double pose_a_state_at=0,pose_b_state_at=0;
  std::vector<PoseTraceRow> pose_trace_rows;
  if(config.feedback_pose_preparation)pose_trace_rows.reserve(100000);
  const auto pose_record=[&](const PoseTraceRow& row){
    if(pose_trace_rows.size()>=100000)throw std::runtime_error("Pose trace capacity");
    pose_trace_rows.push_back(row);
  };
  std::ofstream pose_trace;
  if(config.feedback_pose_preparation) {
    pose_trace.open(config.pose_trace);pose_trace<<std::setprecision(17);
    if(!pose_trace)throw std::runtime_error("Pose trace unavailable");
  }
  const auto pose_observe=[&](const Feedback& value,unsigned motor) {
    const unsigned code=(unsigned(value.data[1])<<8)|value.data[2];
    pose::Sample sample{value.received_ns,code,value.status,value.mos_temperature,value.rotor_temperature,value.velocity};
    (motor==1?pose_observations.a:pose_observations.c).observe(sample);
    pose_record({motor==1?'A':'C',sample,0,0,0,0,0});
  };''')
    text=replace(text,'      feedback_path=path;',
                 '      feedback_path=path;\n      if(config.feedback_pose_preparation)pose_observe(*value,3);')
    text=replace(text,'  const auto drain_guard_feedback=[&] {', '''  rclcpp::Subscription<RawFrame>::SharedPtr pose_a_sub;
  const auto accept_pose_a=[&](RawFrame::ConstSharedPtr frame) {
    try {const auto value=pose::raw_feedback(*frame,1);if(value)pose_observe(*value,1);}
    catch(const std::exception& error){guard_fault=error.what();}
  };
  if(config.feedback_pose_preparation)pose_a_sub=node->create_subscription<RawFrame>(
    (config.topic_prefix.empty()?std::string("/can/main"):config.topic_prefix+"/can")+"/clients/"+config.pose_a_token+"/rx",
    rclcpp::QoS(8).best_effort(),[&](RawFrame::ConstSharedPtr frame){accept_pose_a(frame);});
  const auto drain_guard_feedback=[&] {''')
    text=replace(text,'    feedback_drain_duration=mono()-began;', '''    if(pose_a_sub)for(unsigned i=0;i<8&&!interrupted&&rclcpp::ok();++i) {
      if(!pose_a_sub->take(sample,info))break;
      accept_pose_a(std::make_shared<RawFrame>(std::move(sample)));
      if(!guard_fault.empty())break;
    }
    feedback_drain_duration=mono()-began;''')
    text=replace(text,'  double guard_bound=0,guard_p=0,guard_v=0,guard_age=0,guard_sample=0;', '''  rclcpp::Subscription<State>::SharedPtr pose_a_state_sub,pose_b_state_sub;
  if(config.feedback_pose_preparation) {
    pose_a_state_sub=node->create_subscription<State>(config.topic_prefix+"/motor_1/state",rclcpp::QoS(1).best_effort(),
      [&](State::ConstSharedPtr value){pose_a_state=value;pose_a_state_at=mono();});
    pose_b_state_sub=node->create_subscription<State>(config.topic_prefix+"/motor_2/state",rclcpp::QoS(1).best_effort(),
      [&](State::ConstSharedPtr value){pose_b_state=value;pose_b_state_at=mono();});
  }
  double guard_bound=0,guard_p=0,guard_v=0,guard_age=0,guard_sample=0;''')
    anchor='    reference_limited=false;reference_guard_age=guard_age;reference_guard_bound=0;'
    text=replace(text,anchor,anchor+'''
    if(config.feedback_pose_preparation) {
      const auto a_client=std::find(bus->client_names.begin(),bus->client_names.end(),config.topic_prefix+"/motor_1/motor_controller");
      const auto a_index=std::distance(bus->client_names.begin(),a_client);
      if(a_client==bus->client_names.end()||size_t(a_index)>=bus->client_tokens.size()||bus->client_tokens[a_index]!=config.pose_a_token)
        throw std::runtime_error("Pose actual A route mismatch");
      const auto disabled=[&](const State::ConstSharedPtr& s,double at,unsigned motor) {
        return s&&now>=at&&now-at<.1&&s->motor_id==motor&&s->phase==0&&s->status==0&&s->ready&&
          !s->host_fault&&!s->device_fault&&!s->target_active&&s->active_source.empty()&&s->control_owner.empty()&&!s->task_active&&
          s->simulated==endpoint_execution_scope::expected_simulated(config.fixed_c_endpoint,config.physical_fixed_c_endpoint,config.topic_prefix)&&
          s->mos_temperature<48&&s->rotor_temperature<48;
      };
      if(!disabled(pose_a_state,pose_a_state_at,1)||!disabled(pose_b_state,pose_b_state_at,2))
        throw std::runtime_error("Pose A/B disabled identity");
      (void)pose_observations.a.latest(now,0);
      pose_pending.reset();
      if(pose_control&&!preparing&&!probing) {
        // Preserve the original deferred C-feedback branch before proposing
        // any state increment. A deferred publication never commits state.
        surface_research::require_static_feedback(target.position,target.velocity,target.kp,target.kd,target.torque,
          guard_p,guard_v,guard_age,true);
        pose_pending=pose_control->propose(now,pose_observations);
        if(pose_pending->done)throw PoseComplete{*pose_pending};
        const auto& p=*pose_pending;
        target.position=p.position;target.kp=p.kp;target.kd=p.kd;target.velocity=target.torque=0;
        reference_guard_bound=p.bound;reference_limited=p.limited;
      }
      guard_age=mono()-guard_sample;
    }''')
    text=replace(text,'before >= start + 26.', 'before >= start + (config.feedback_pose_preparation?7.:26.)')
    text=replace(text,'    else axis.publisher->publish(message);', '''    else axis.publisher->publish(message);
    if(!neutral&&pose_pending) {
      pose_control->commit(*pose_pending);
      pose_record({'P',{},pose_pending->time,0,0,0,0});
      pose_pending.reset();
    }''')
    text=replace(text,'        << ",\\\"bounded_unloaded_return\\\":" << (config.bounded_unloaded_return?"true":"false")',
        '''        << ",\\\"feedback_pose_preparation\\\":" << (config.feedback_pose_preparation?"true":"false")
        << ",\\\"pose_revision\\\":" << (pose_control?pose_control->state().revision:0)
        << ",\\\"pose_phase\\\":" << (pose_control?int(pose_control->state().phase):-1)
        << ",\\\"bounded_unloaded_return\\\":" << (config.bounded_unloaded_return?"true":"false")''')
    text=replace(text,'          if(!ready)++readiness_input_waits;', '''          if(ready&&config.feedback_pose_preparation) {
            try{(void)pose_observations.a.latest(now,0);}
            catch(const std::exception&){ready=false;}
            ready=ready&&pose_a_state&&pose_b_state&&now-pose_a_state_at<.1&&now-pose_b_state_at<.1;
          }
          if(!ready)++readiness_input_waits;''')
    text=replace(text,'      if (event.kind == moving_unloaded_stream::Kind::Release) {', '''      if (event.kind == moving_unloaded_stream::Kind::Release) {
        if(config.feedback_pose_preparation)throw std::runtime_error("Pose success requires its own arrival/unload state");''')
    text=replace(text,'scheduled_start_ns+26000000000ULL',
                 'scheduled_start_ns+(config.feedback_pose_preparation?7000000000ULL:26000000000ULL)')
    text=replace(text,'        gate.bind_start(start);', '''        if(config.feedback_pose_preparation) {
          drain_guard_feedback();const double initialized=mono();
          if(!guard_fault.empty())throw std::runtime_error(guard_fault);
          pose_control=std::make_unique<pose::Controller>(start,config.pose_original_a,config.pose_original_c,
            pose_observations,plan.sample(3,0).position,initialized);
          pose_record({'G',{},initialized,start,config.pose_original_a,config.pose_original_c,plan.sample(3,0).position});
        }
        gate.bind_start(start);''')
    text=replace(text,'      const auto endpoint = gate.tick(now);', '''      if(pose_control&&now>=pose_control->deadline()) {
        const double deadline=pose_control->deadline();
        drain_guard_feedback();if(!guard_fault.empty())throw std::runtime_error(guard_fault);
        const auto p=pose_control->propose(mono(),pose_observations);
        if(!p.done)throw std::runtime_error("Pose incomplete at deadline");
        pose_control->commit(p);pose_record({'W',{},p.time,0,0,0,0});
        release_trigger=deadline;release_received=mono();success=finished=true;reason="pose_preparation_complete";break;
      }
      const auto endpoint = gate.tick(now);''')
    text=replace(text,'          } catch (const surface_research::StaticFeedbackPending &) {', '''          } catch (const PoseComplete& complete) {
            release_trigger=pose_control->deadline();release_received=mono();
            pose_control->commit(complete.proposal);pose_record({'W',{},complete.proposal.time,0,0,0,0});
            pose_pending.reset();success=finished=true;reason="pose_preparation_complete";
          } catch (const surface_research::StaticFeedbackPending &) {
            if(pose_pending){pose_record({'D',{},pose_pending->time,0,0,0,0});pose_pending.reset();}''')
    text=replace(text,'  if (!neutral_errors.empty()) reason += "; neutral_publish_or_log_failed";','''  if(config.feedback_pose_preparation) {
    for(const auto& row:pose_trace_rows) {
      if(row.kind=='A'||row.kind=='C') {
        const auto& v=row.sample;
        pose_trace<<row.kind<<' '<<v.ns<<' '<<v.code<<' '<<v.velocity<<' '<<v.status<<' '<<v.mos<<' '<<v.rotor<<'\\n';
      } else if(row.kind=='G')pose_trace<<"GO "<<row.go<<' '<<row.time<<' '<<row.a<<' '<<row.c<<' '<<row.reference<<'\\n';
      else pose_trace<<(row.kind=='P'?"PUBLISH ":row.kind=='W'?"WITHDRAW ":"DEFER ")<<row.time<<'\\n';
    }
    pose_trace.close();if(!pose_trace){success=false;reason+="; pose_trace_finalize_failed";}
  }
  if (!neutral_errors.empty()) reason += "; neutral_publish_or_log_failed";''')
    anchor='\n    << ",\\\"bounded_unloaded_return\\\":" << (config.bounded_unloaded_return?"true":"false")'
    text=replace(text,anchor,'''    << ",\\\"feedback_pose_preparation\\\":" << (config.feedback_pose_preparation?"true":"false")
    << ",\\\"feedback_pose_header_sha256\\\":\\\"" << FEEDBACK_POSE_SHA256 << "\\\""
    << ",\\\"feedback_pose_raw_header_sha256\\\":\\\"" << FEEDBACK_POSE_RAW_SHA256 << "\\\""
    << ",\\\"pose_original_a\\\":" << (config.feedback_pose_preparation?config.pose_original_a:0)
    << ",\\\"pose_original_c\\\":" << (config.feedback_pose_preparation?config.pose_original_c:0)
    << ",\\\"pose_trace\\\":" << json(config.pose_trace)
    << ",\\\"pose_A_feedback_count\\\":" << pose_observations.a.count()
    << ",\\\"pose_C_feedback_count\\\":" << pose_observations.c.count()
    << ",\\\"pose_phase\\\":" << (pose_control?int(pose_control->state().phase):-1)
'''+anchor)
    text=replace(text,'      << "\\\",\\\"bounded_return_header_sha256\\\":\\\"" << BOUNDED_REFERENCE_SHA256',
        '''      << "\\\",\\\"feedback_pose_header_sha256\\\":\\\"" << FEEDBACK_POSE_SHA256
      << "\\\",\\\"feedback_pose_raw_header_sha256\\\":\\\"" << FEEDBACK_POSE_RAW_SHA256
      << "\\\",\\\"bounded_return_header_sha256\\\":\\\"" << BOUNDED_REFERENCE_SHA256''')
    text=replace(text,'    if (plan.duration != 26. || plan.axes.size() != 1 || plan.axes.begin()->first != 3)',
        '''    if(config.feedback_pose_preparation)validate_pose_plan(plan);
    if (plan.duration != (config.feedback_pose_preparation?7.:26.) || plan.axes.size() != 1 || plan.axes.begin()->first != 3)''')
    text=replace(text, '    << ",\\\"release_protocol\\\":\\\"motion_triggered_unloaded26_v1\\\""',
        '    << ",\\\"release_protocol\\\":" << json(config.feedback_pose_preparation?"feedback_pose_prepare7_v1":"motion_triggered_unloaded26_v1")')
    path.write_text(text)
    driver=Path('/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session647-physical-deployment001/drivers/AC/source')
    driver_text=(driver/'src/protocol.cpp').read_text()
    (source/'driver_mit_encoder.cpp').write_text(driver_text[:driver_text.index('Frame special_frame(')]+'} // namespace dm_motor\n')
    (source/'driver-include/dm_motor_control').mkdir(parents=True)
    shutil.copyfile(driver/'include/dm_motor_control/core.hpp',source/'driver-include/dm_motor_control/core.hpp')
    cmake=source/'CMakeLists.txt';text=cmake.read_text()
    block='''
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/feedback_pose_preparation.hpp" FEEDBACK_POSE_SHA256)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/feedback_pose_raw.hpp" FEEDBACK_POSE_RAW_SHA256)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS feedback_pose_preparation.hpp feedback_pose_raw.hpp)
target_compile_definitions(rig_plan_stream PRIVATE FEEDBACK_POSE_SHA256="${FEEDBACK_POSE_SHA256}" FEEDBACK_POSE_RAW_SHA256="${FEEDBACK_POSE_RAW_SHA256}")
'''
    text=replace(text,'include(CTest)',block+'\ninclude(CTest)')
    text=replace(text,'file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/plan_stream.cpp" RIG_SOURCE_SHA256)', 'set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS plan_stream.cpp)\nfile(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/plan_stream.cpp" RIG_SOURCE_SHA256)')
    for name in ('test_feedback_pose_preparation','replay_feedback_pose_preparation'):
        text+=f'\nadd_executable({name} {name}.cpp)\ntarget_compile_features({name} PRIVATE cxx_std_17)\ntarget_compile_options({name} PRIVATE -Wall -Wextra -Werror -UNDEBUG)\ntarget_compile_definitions({name} PRIVATE BOUNDED_REFERENCE_GUARD_HEADER="static_loading_guard.hpp")\n'
    text+='add_test(NAME feedback_pose_preparation COMMAND test_feedback_pose_preparation)\n'
    text+='''
add_executable(test_feedback_pose_source test_feedback_pose_source.cpp driver_mit_encoder.cpp)
target_include_directories(test_feedback_pose_source PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated" "${CMAKE_CURRENT_SOURCE_DIR}/driver-include")
target_compile_features(test_feedback_pose_source PRIVATE cxx_std_17)
target_compile_options(test_feedback_pose_source PRIVATE -Wall -Wextra -Werror -UNDEBUG)
get_target_property(pose_definitions rig_plan_stream COMPILE_DEFINITIONS)
target_compile_definitions(test_feedback_pose_source PRIVATE ${pose_definitions})
ament_target_dependencies(test_feedback_pose_source rclcpp dm_motor_interfaces can_bus)
add_test(NAME feedback_pose_source COMMAND test_feedback_pose_source)
'''
    cmake.write_text(text)
    return put(output/'PREPARED.json',dict(builder=ref(__file__),original=ref(original/'source/plan_stream.cpp'),
        source=ref(path),dependencies=[ref(source/n)for n in names],hardware_admission=False,build_started=False))
