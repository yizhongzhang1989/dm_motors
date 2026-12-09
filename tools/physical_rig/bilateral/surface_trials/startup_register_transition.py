"""Prospective, exact-scope update of the existing all-off transition template."""
import ast


def upgrade(source, helper):
    def replace(old, new):
        nonlocal source
        if source.count(old) != 1:
            raise ValueError('Unrecognized transition template: ' + old[:100])
        source = source.replace(old, new)

    if 'startup_register_chronology' in source or 'tx_completed' in source:
        raise ValueError('Template already changed; do not apply twice')
    replace('def main():\n',
            'def main():\n import startup_register_chronology as reg_chrono\n'
            + ' assert m.ref(reg_chrono.__file__)=='+repr(helper)+'\n')
    replace('from can_bus.msg import Frame,Status',
            'from can_bus.msg import Frame,Status,TxCompletion')
    replace(' def save_event(kind,**values):',
            " completion_trace=gzip.open(O/'send-completions.jsonl.gz','xt',compresslevel=1);completions=[]\n"
            " def oncompleted(msg):\n"
            "  message=asdict(msg)\n"
            "  if not reg_chrono.capture_read_completion(message):return\n"
            "  row=dict(stage=stage,at=time.monotonic_ns(),message=message);completions.append(row);completion_trace.write(json.dumps(row,separators=(',',':'))+'\\n')\n"
            ' def save_event(kind,**values):')
    replace(' def pump():',
            " subs.append(node.create_subscription(TxCompletion,'/can/main/tx_completed',oncompleted,QoSProfile(depth=8192,reliability=ReliabilityPolicy.BEST_EFFORT)))\n"
            ' def pump():')
    replace("  else:raise RuntimeError('Status drain capacity exceeded')\n",
            "  else:raise RuntimeError('Status drain capacity exceeded')\n"
            "  sub=subs[3]\n"
            "  for _ in range(8192):\n"
            "   with sub.handle:sample=sub.handle.take_message(sub.msg_type,sub.raw)\n"
            "   if sample is None:break\n"
            "   oncompleted(sample[0])\n"
            "  else:raise RuntimeError('Completion drain capacity exceeded')\n")
    replace("and statuses[-1]['message']['epoch']!=previous_epoch,'new broker observer endpoint matching',5.)",
            "and statuses[-1]['message']['epoch']!=previous_epoch and reg_chrono.publisher_identity(node,subs),'new broker observer endpoint matching',5.)")
    replace("save_event('observer_endpoints_matched_before_drivers',publisher_counts=[node.count_publishers(sub.topic_name)for sub in subs],broker_epoch=statuses[-1]['message']['epoch'])",
            "observer_graph=reg_chrono.publisher_identity(node,subs);assert observer_graph,'Incomplete observer identity before drivers'\n"
            "    save_event('observer_endpoints_matched_before_drivers',publisher_counts=[node.count_publishers(sub.topic_name)for sub in subs],broker_epoch=statuses[-1]['message']['epoch'],observer_publishers=observer_graph)")
    replace("and statuses[-1]['message']['epoch']==bind['old_epoch'],'Existing latched broker status',5.)",
            "and statuses[-1]['message']['epoch']==bind['old_epoch'] and reg_chrono.publisher_identity(node,subs),'Existing latched broker status',5.)")
    old_start = source.index(' def registers():\n')
    old_end = source.index(' def finalize(', old_start)
    old_registers = source[old_start:old_end]
    retained = old_registers[old_registers.index("   assert out['9']==WD[i]"):]
    new_registers = ''' def registers():
  # TX stamps are post-send-return; match the actual successful send interval.
  drain();values={};matched=next(x for x in events if x['kind']=='observer_endpoints_matched_before_drivers'and x['stage']==stage)
  assert matched['observer_publishers'] and reg_chrono.publisher_identity(node,subs)==matched['observer_publishers'],'Startup observer identity changed'
  status=statuses[-1]['message'];assert status['epoch']==new_epoch==matched['broker_epoch'] and status['clients']==3
  assert len(status['client_tokens'])==len(status['client_names'])==3 and len(set(status['client_tokens']))==3
  clients=dict(zip(status['client_names'],status['client_tokens']));assert set(clients)=={'/motor_'+str(i)+'/motor_controller'for i in PORTS}
  for i in PORTS:
   audit=dict(axis=i,start=matched['at'],end=time.monotonic(),method='driver startup reads joined to genuine host-send intervals',joins=[]);readbacks[stage+'-'+str(i)]=audit;out={}
   for rid in (7,9,10,21,22,23,32,80):
    name='/motor_'+str(i)+'/motor_controller'
    join=reg_chrono.join_read(raw,completions,stage=stage,axis=i,rid=rid,epoch=new_epoch,token=clients[name],client_name=name,matched_ns=int(matched['at']*1e9),now_ns=time.monotonic_ns())
    word=join['raw'];out[str(rid)]=struct.unpack('<f',struct.pack('<I',word))[0]if rid in (21,22,23,32,80)else word
    audit['joins'].append(join)
'''+retained
    source=source[:old_start]+new_registers+source[old_end:]
    replace('gc.enable();trace.close();node.destroy_node();rclpy.shutdown();result.update(',
            "gc.enable();trace.close();completion_trace.close();node.destroy_node();rclpy.shutdown();result.update(completion_wire=m.ref(O/'send-completions.jsonl.gz'),startup_register_chronology=m.ref(reg_chrono.__file__),")
    ast.parse(source)
    return source


def upgrade_finalizer(source, helper):
    """Use the independently captured completion log in the existing audit."""
    def replace(old, new):
        nonlocal source
        if source.count(old) != 1:
            raise ValueError('Unrecognized finalizer template: ' + old[:100])
        source = source.replace(old, new)

    replace("wd={1:4000,2:1000,3:2000};",
            'sys.path.insert(0,'+repr(str(__import__('pathlib').Path(helper['path']).parent))+')\n'
            'import startup_register_chronology as reg_chrono\n'
            'assert m.ref(reg_chrono.__file__)=='+repr(helper)+"==r['startup_register_chronology']\n"
            "assert m.ref(r['completion_wire']['path'])==r['completion_wire']\n"
            "completions=[json.loads(line)for line in gzip.open(r['completion_wire']['path'],'rt')]\n"
            "wd={1:4000,2:1000,3:2000};")
    replace("assert matched['publisher_counts']==[1,1,1]",
            "assert matched['publisher_counts']==[1,1,1,1] and matched['observer_publishers']\n"
            "ss=r['final_status']['message'];assert ss['epoch']==r['epoch']==matched['broker_epoch']\n"
            "assert len(ss['client_names'])==len(ss['client_tokens'])==3 and len(set(ss['client_tokens']))==3\n"
            "clients=dict(zip(ss['client_names'],ss['client_tokens']));assert set(clients)=={'/motor_'+str(i)+'/motor_controller'for i in wd}")
    begin=source.index('        txs=[v for v in wire')
    end=source.index('    rr=[v for v in wire',begin)
    source=source[:begin]+'''        name='/motor_'+str(axis)+'/motor_controller'
        join=reg_chrono.join_read(wire,completions,stage=stage,axis=axis,rid=rid,epoch=r['epoch'],token=clients[name],client_name=name,matched_ns=int(matched['at']*1e9),now_ns=int(r['finished']*1e9))
        actual=next(v for v in r['readbacks'][stage+'-'+str(axis)]['joins']if v['rid']==rid)
        assert actual==join,'Independent startup join disagrees with transition'
        joins.append(dict(axis=axis,**join))
'''+source[end:]
    replace('startup_read_joins=joins,disabled_tails=tails,',
            "startup_read_joins=joins,completion_wire=r['completion_wire'],startup_register_chronology=r['startup_register_chronology'],disabled_tails=tails,")
    ast.parse(source)
    return source


def upgrade_epoch_decoder(source, helper):
    """Preserve legacy decoding; new captures require their real send receipt."""
    def replace(old,new):
        nonlocal source
        if source.count(old)!=1:
            raise ValueError('Unrecognized epoch decoder: '+old[:100])
        source=source.replace(old,new)
    replace('def decode(result,binding,rows,fresh):',
            'import sys\n'
            'sys.path.insert(0,'+repr(str(__import__('pathlib').Path(helper['path']).parent))+')\n'
            'import startup_register_chronology as reg_chrono\n'
            'CHRONOLOGY_HELPER='+repr(helper)+'\n'
            'def decode(result,binding,rows,fresh,completions=None):')
    old=" tx=[r for r in rows if r['kind']=='TX' and r['id']==2047 and r['stage']==stage and r['data']=='0200335000000000' and r['ns']<rx['ns']]\n assert len(tx)==1 and math.isfinite(value)"
    new=""" if result.get('startup_register_chronology'):
  assert ref(reg_chrono.__file__)==CHRONOLOGY_HELPER==result['startup_register_chronology']
  assert completions is not None,'Missing actual completion log for new startup'
  matched=next(v for v in result['events']if v['kind']=='observer_endpoints_matched_before_drivers'and v['stage']==stage)
  assert matched['broker_epoch']==result['epoch'] and matched['observer_publishers']
  name='/motor_2/motor_controller'
  join=reg_chrono.join_read(rows,completions,stage=stage,axis=2,rid=80,epoch=result['epoch'],token=binding['tokens'][name],client_name=name,matched_ns=int(matched['at']*1e9),now_ns=int(result['finished']*1e9))
  tx=[r for r in rows if r['kind']=='TX' and r['stage']==stage and r['ns']==join['tx'] and r['id']==2047 and r['data']=='0200335000000000']
 else:
  tx=[r for r in rows if r['kind']=='TX' and r['id']==2047 and r['stage']==stage and r['data']=='0200335000000000' and r['ns']<rx['ns']]
 assert len(tx)==1 and math.isfinite(value)"""
    replace(old,new)
    replace(" rows=list(map(json.loads,gzip.open(wp,'rt')));out=decode(read(rp),binding,rows,fresh)",
            " rows=list(map(json.loads,gzip.open(wp,'rt')));result=read(rp);completions=None\n"
            " if result.get('startup_register_chronology'):\n"
            "  cr=result['completion_wire'];assert ref(cr['path'])==cr\n"
            "  completions=list(map(json.loads,gzip.open(cr['path'],'rt')))\n"
            " out=decode(result,binding,rows,fresh,completions)")
    ast.parse(source)
    return source
