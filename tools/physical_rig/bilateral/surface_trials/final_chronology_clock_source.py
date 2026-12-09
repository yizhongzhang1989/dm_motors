"""Update only clock conversion in an existing event-bound monitor copy.

Keep the evolved event-binding, eligibility, deadline and physical guard code.
Never replace that class wholesale with its older fixed-duration ancestor.
"""
import ast
import math
from pathlib import Path
from source_priority import replace_once


def install(source):
    nodes=[n for n in ast.parse(source).body if isinstance(n,ast.ClassDef)and n.name=='FinalSampleChronology']
    if len(nodes)!=1:
        raise ValueError('Expected one final chronology class')
    node=nodes[0];lines=source.splitlines(keepends=True)
    original=''.join(lines[node.lineno-1:node.end_lineno]);changed=original
    helper=Path(__file__).with_name('final_chronology.py').read_text()
    begin=helper.index('        # Callback entry precedes')
    end=helper.index('        matching=',begin)
    old="""        age=req['source_now_ns']-req['source_stamp_ns']
        if not (0<=age<20_000_000 and req['source_stamp_ns']<=ack['source_stamp_ns']):
            return None
        published=req['observed_at']-age*1e-9
        if published<end:
            return None
"""
    changed=replace_once(changed,old,helper[begin:end].replace('publication_interval(req)','final_publication_interval(req)'))
    changed=replace_once(changed,"if not (end<=published<=first['time']<=end+.004",
        "if not (end<=first['time']<=end+.004\n                and final_clock_overlaps(interval,end,first['time'])")
    changed=replace_once(changed,'        return dict(raw=raw,active_tx=active,first_zero=first,source_publication=published,',
        "        published=(interval['lower']+interval['upper'])/2\n"
        '        return dict(raw=raw,active_tx=active,first_zero=first,source_publication=published,\n'
        '                    source_publication_interval=interval,')
    def methods(text):
        return {n.name:ast.dump(n)for n in ast.parse(text).body[0].body if isinstance(n,ast.FunctionDef)}
    before,after=methods(original),methods(changed)
    assert before.keys()==after.keys()
    assert all(before[k]==after[k]for k in before if k!='prove')
    imports='from source_clock_interval import publication_interval as final_publication_interval, overlaps as final_clock_overlaps\n'
    result=''.join(lines[:node.lineno-1])+imports+changed+''.join(lines[node.end_lineno:])
    ast.parse(result)
    return result


def align_coverage_phases(source, phases):
    """Set reporting windows from the selected plan; no target/guard changes."""
    phases=tuple(phases)
    if not(len(phases)>=2 and phases[0]==0. and phases[-1]==26.
           and all(type(v)in(int,float)and math.isfinite(v)for v in phases)
           and all(a<b for a,b in zip(phases,phases[1:]))):
        raise ValueError('Expected ordered selected phases spanning26s')
    tree=ast.parse(source);lines=source.splitlines(keepends=True)
    for name in('PHASES','LOAD_PHASES'):
        found=[n for n in tree.body if isinstance(n,ast.Assign)and any(isinstance(t,ast.Name)and t.id==name for t in n.targets)]
        if len(found)!=1 or found[0].lineno!=found[0].end_lineno:
            raise ValueError('Expected one simple '+name+' assignment')
        lines[found[0].lineno-1]=name+' = '+repr(phases)+'\n'
    result=''.join(lines);ast.parse(result)
    return result
