"""Prepare a monitor candidate with A/B feedback separated from state traffic.

This changes executor routing only. C feedback retains its original node,
counter and pump. The additional A/B pump runs after C and before the main
queue, with the same bounded six-callback / 250 us budget as C. Source and raw
wire evidence remain ahead of both. No motor action occurs in this module.
"""
import ast


def transform(source):
    replacements = [
        ("    c_feedback_executor.add_node(c_feedback_node)\n",
         "    c_feedback_executor.add_node(c_feedback_node)\n"
         "    ab_feedback_count=[0]\n"
         "    ab_feedback_node=Node('contact_monitor_abfb_'+uuid.uuid4().hex[:8],context=node.context,start_parameter_services=False,enable_rosout=False)\n"
         "    ab_feedback_executor=SingleThreadedExecutor(context=node.context)\n"
         "    ab_feedback_executor.add_node(ab_feedback_node)\n"),
        ("else c_feedback_count if method==monitor.feedback and prefix==(3,) else wire_count",
         "else c_feedback_count if method==monitor.feedback and prefix==(3,) else ab_feedback_count if method==monitor.feedback and prefix in ((1,),(2,)) else wire_count"),
        ("(c_feedback_node if a==3 else node).create_subscription(MotorFeedback",
         "(c_feedback_node if a==3 else ab_feedback_node).create_subscription(MotorFeedback"),
        ("                if not stop_batch(): bounded_callbacks(c_feedback_executor,c_feedback_count,time.monotonic,6,.00025,stop_batch)\n",
         "                if not stop_batch(): bounded_callbacks(c_feedback_executor,c_feedback_count,time.monotonic,6,.00025,stop_batch)\n"
         "                if not stop_batch(): bounded_callbacks(ab_feedback_executor,ab_feedback_count,time.monotonic,6,.00025,stop_batch)\n"),
        ("        c_feedback_executor.remove_node(c_feedback_node)\n",
         "        ab_feedback_executor.remove_node(ab_feedback_node)\n"
         "        ab_feedback_executor.shutdown(timeout_sec=0.)\n"
         "        ab_feedback_node.destroy_node()\n"
         "        c_feedback_executor.remove_node(c_feedback_node)\n"),
    ]
    changed=source
    for old,new in replacements:
        if changed.count(old)!=1:
            raise ValueError('Monitor routing anchor differs: '+old)
        changed=changed.replace(old,new,1)
    before,after=ast.parse(source),ast.parse(changed)
    def preserved(tree):
        return [ast.dump(node,include_attributes=False) for node in tree.body
                if not isinstance(node,ast.FunctionDef) or node.name!='main']
    if preserved(before)!=preserved(after):
        raise ValueError('Non-runtime monitor policy changed')
    return changed
