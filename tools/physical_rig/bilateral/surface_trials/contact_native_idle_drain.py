"""Prepare an early exit from an empty native-observation executor poll.

Retain the original eight-callback ceiling, cadence, native freshness checks,
and checks immediately before and after each poll. This introduces no motor I/O.
"""
import ast


def transform(source):
    tree=ast.parse(source)
    fn=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='native_priority_drain')
    lines=source.splitlines(True);old=''.join(lines[fn.lineno-1:fn.end_lineno])
    new=old.replace("            executor.spin_once(timeout_sec=0.)\n",
                    "            before_calls = sum(row['calls'] for row in pump_timing['native'].values())\n"
                    "            executor.spin_once(timeout_sec=0.)\n")
    anchor="            check_failure()\n    finally:\n"
    if old.count('executor.spin_once(timeout_sec=0.)')!=1 or new.count(anchor)!=1 or 'before_calls' in old:
        raise ValueError('Native drain source differs')
    new=new.replace(anchor,"            check_failure()\n"
                    "            if sum(row['calls'] for row in pump_timing['native'].values()) == before_calls:\n"
                    "                break\n    finally:\n")
    lines[fn.lineno-1:fn.end_lineno]=[new];result=''.join(lines)
    def others(s):return [ast.dump(n,include_attributes=False)for n in ast.parse(s).body
                          if not isinstance(n,ast.FunctionDef) or n.name!='native_priority_drain']
    if others(source)!=others(result):raise ValueError('Unrelated parent code changed')
    return result
