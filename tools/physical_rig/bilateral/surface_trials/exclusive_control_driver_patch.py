"""Stage an explicitly private exclusive-control prototype on the deployed source.

No installed file is changed. Request kind14 reuses existing wire fields; the
private capability/operation contract is documented alongside the experiment.
"""
import hashlib

BASE_SHA256 = 'c07e8ed956760b27c09b9697e93f089565447ed535461ca5309bcdec72b8bf50'


def stage(original):
    assert hashlib.sha256(original.encode()).hexdigest() == BASE_SHA256
    text = original
    changes = []

    def replace(before, after):
        nonlocal text
        assert text.count(before) == 1, (before, text.count(before))
        text = text.replace(before, after)
        changes.append(dict(before=before, after=after))

    replace('#include <condition_variable>', '#include <condition_variable>\n#include "exclusive_control.hpp"\n#include <cstdlib>')
    replace('  std::string active_session, active_source;',
            '  ExclusiveControl exclusive;\n  std::atomic<bool> exclusive_mode{false};\n  std::string active_session, active_source;')
    replace('    configure_single();', '''    const bool require_exclusive_control=declare_parameter<bool>(
      "require_exclusive_control",false,startup_only);
    configure_single();
    for(auto& axis:axes_) {
      axis->exclusive=ExclusiveControl(require_exclusive_control);
      axis->exclusive_mode.store(require_exclusive_control,std::memory_order_release);
    }''')
    replace('  void reset_targets(Axis & axis)\n  {',
            '  void reset_targets(Axis & axis)\n  {\n    axis.exclusive.revoke_writer();')
    replace('  void create_axis_interfaces(Axis & axis, const rclcpp::QoS & state_qos)', '''  void authorize_exclusive_request(Axis& axis, const Request& req) const
  {
    const bool stop=(req.kind==Request::OPERATION && req.operation==Request::DISABLE) ||
                    (req.kind==Request::LEGACY_ENABLE && !req.data);
    const bool reset=(req.kind==Request::OPERATION && req.operation==Request::RESET_HOST_FAULT) ||
                     req.kind==Request::LEGACY_RESET;
    if(!stop)axis.exclusive.authorize_root(req.client_id,req.token,steady_seconds(),reset);
  }

  void create_axis_interfaces(Axis & axis, const rclcpp::QoS & state_qos)''')
    replace('  {\n    require_ready(axis);\n    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());',
            '  {\n    axis.exclusive.authorize_target(msg.client_id,msg.token,time);\n    require_ready(axis);\n    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());')
    replace('        std::shared_ptr<const InputTarget> input = std::make_shared<InputTarget>(', '''        // Fenced ingress and takeover share the control mutex. An obsolete
        // publisher cannot overwrite the latest slot belonging to the owner.
        std::unique_lock<std::mutex> exclusive_lock(mutex_,std::defer_lock);
        if(axis.exclusive_mode.load(std::memory_order_acquire)) {
          exclusive_lock.lock();
          try {axis.exclusive.authorize_target(msg->client_id,msg->token,steady_seconds());}
          catch(const std::exception& e) {++axis.rejected;target_reply(axis,*msg,false,e.what());return;}
        }
        std::shared_ptr<const InputTarget> input = std::make_shared<InputTarget>(''')
    replace('          require_ready(axis);\n          const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());',
            '          axis.exclusive.authorize_target("","",steady_seconds());\n          require_ready(axis);\n          const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());')

    # Authorization lives inside each mutating handler's existing mutex, not
    # in a preliminary check that could race lease expiry or a handover.
    for kind, variable in [('Request::LEASE','req'),('Request::OPERATION','req'),
                           ('Request::REGISTERS','req'),('12','req'),
                           ('Request::LEGACY_ENABLE','req'),('Request::LEGACY_RESET','req'),
                           ('Request::TASK_START','request'),('Request::TASK_CANCEL','request')]:
        start = text.index('    axis.handlers['+kind+'] =')
        end = text.index('\n    axis.', start+1)
        before = text[start:end]
        after = before
        if kind == 'Request::LEGACY_RESET':
            after = after.replace('const Request::SharedPtr,', 'const Request::SharedPtr req,')
        assert after.count('try {') == 1
        after = after.replace('try {', 'try {\n          authorize_exclusive_request(axis,*'+variable+');', 1)
        replace(before, after)
    replace('          require_ready(axis);\n          if (axis.task) {throw std::runtime_error("stop the active task before changing control frequency");}',
            '          authorize_exclusive_request(axis,*request);\n          require_ready(axis);\n          if (axis.task) {throw std::runtime_error("stop the active task before changing control frequency");}')
    replace('          validate_task(axis, *definition);',
            '          validate_task(axis, *definition);\n          axis.exclusive.revoke_writer();')
    replace('          axis.task->cancel_requested = true;',
            '          axis.exclusive.revoke_writer();\n          axis.task->cancel_requested = true;')
    replace('    axis.handlers[Request::THERMAL_LIMITS] =\n      [this](const Request::SharedPtr request, Reply::SharedPtr response) {',
            '    axis.handlers[Request::THERMAL_LIMITS] =\n      [this, &axis](const Request::SharedPtr request, Reply::SharedPtr response) {\n        {std::lock_guard<std::mutex> guard(mutex_);authorize_exclusive_request(axis,*request);}')
    replace('    axis.reply_publisher = create_publisher<Reply>(', '''    axis.handlers[ExclusiveControl::request_kind] =
      [this, &axis](const Request::SharedPtr req, Reply::SharedPtr response) {
        std::lock_guard<std::mutex> guard(mutex_);
        try {
          const double time=steady_seconds();require_ready(axis);
          const auto state=axis.bus->snapshot(axis.config.name,time);
          const auto stationary_disabled=[&] {
            if(state.phase!=Phase::Disabled || state.feedback.status!=0 ||
               state.feedback_age<0 || state.feedback_age>.020 || std::abs(state.feedback.v)>.05)
              throw std::runtime_error("Exclusive claim/release requires fresh stationary disabled feedback");
          };
          if(req->operation==ExclusiveControl::Claim) {
            stationary_disabled();
            const auto token=new_token();auto next=axis.exclusive;
            next.claim(req->client_id,token,req->duration,time);
            reset_targets(axis);axis.exclusive=std::move(next);
            axis.exclusive_mode.store(true,std::memory_order_release);response->token=token;
          } else if(req->operation==ExclusiveControl::Renew) {
            axis.exclusive.renew(req->client_id,req->token,req->duration,time);response->token=req->token;
          } else if(req->operation==ExclusiveControl::Release) {
            stationary_disabled();axis.exclusive.release(req->client_id,req->token,time);reset_targets(axis);
          } else if(req->operation==ExclusiveControl::Delegate) {
            if(axis.streamed_target || axis.task)throw std::runtime_error("Active output requires atomic brake takeover");
            const auto token=new_token();
            axis.exclusive.delegate(req->client_id,req->token,req->owner,token,time);response->token=token;
          } else if(req->operation==ExclusiveControl::Takeover) {
            auto next=axis.exclusive;const auto token=new_token();
            next.delegate(req->client_id,req->token,req->client_id,token,time);
            auto target=from_message(req->task.target);
            if(target.mode!=Mode::Mit || target.kp!=0 || target.position!=0 || target.velocity!=0 ||
               target.torque!=0 || target.kd<=0 || state.phase!=Phase::Enabled ||
               state.feedback_age<0 || state.feedback_age>.020)
              throw std::invalid_argument("Takeover requires fresh enabled MIT state and zero-P/zero-FF native braking");
            check_target(axis,target,state);
            auto& o=target.provenance;o.present=true;o.source_id=req->client_id;
            o.publisher_id="exclusive_takeover";o.lifecycle=axis.command_lifecycle+1;o.sequence=req->request_id;
            o.source_stamp_ns=rclcpp::Time(req->header.stamp).nanoseconds();
            o.accepted_steady=static_cast<uint64_t>(time*1e9);o.valid_until_steady=static_cast<uint64_t>((time+.020)*1e9);
            // Bus::command validates before replacing the pending native target.
            // The new fence is committed only after that succeeds, under one lock.
            submit(axis,target,time);end_task(axis,false,"Exclusive brake takeover");reset_targets(axis);
            axis.exclusive=std::move(next);axis.active=target;axis.requested=target;
            axis.active_source=req->client_id;axis.sequence=req->request_id;
            axis.streamed_target=true;axis.target_deadline=time+.020;response->token=token;
          } else throw std::invalid_argument("Unknown exclusive control operation");
          response->success=true;response->remaining=axis.exclusive.remaining(time);
          response->target_sequence=axis.exclusive.revision();
          response->message="Exclusive control transition committed; STOP remains unconditional";
        }catch(const std::exception& error){rejection(*response,error);}
      };
    axis.reply_publisher = create_publisher<Reply>(''')
    replace('            if (axis->bus->ready()) {\n              if (!axis->active_session.empty()',
            '            if (axis->bus->ready()) {\n              if(axis->exclusive.expire(time))stop_axis(*axis,"Exclusive owner expired");\n              if (!axis->active_session.empty()')
    replace('                neutral_axis(*axis, "Setpoint validity expired");',
            '                if(axis->exclusive.required())stop_axis(*axis,"Exclusive writer validity expired");\n                else neutral_axis(*axis, "Setpoint validity expired");')
    replace('      msg.control_owner = "";', '      msg.control_owner = axis->exclusive.owner();')
    replace('      msg.lease_remaining = std::max(0.0, session_deadline(*axis, axis->active_session) - time);',
            '      msg.lease_remaining = axis->exclusive.required() ? axis->exclusive.remaining(time) :\n        std::max(0.0, session_deadline(*axis, axis->active_session) - time);')
    replace('int main(int argc, char ** argv)\n{', '''int main(int argc, char ** argv)
{
  const char* domain=std::getenv("ROS_DOMAIN_ID");
  if(!domain || std::string(domain)!="209") {
    std::fprintf(stderr,"Exclusive-control prototype requires private ROS domain209\\n");return 2;
  }''')
    restored = text
    for change in reversed(changes):
        assert restored.count(change['after']) == 1
        restored = restored.replace(change['after'], change['before'])
    assert restored == original
    return text, changes
