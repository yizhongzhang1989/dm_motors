"""Independent saved-data join for the new final-sample chronology contract."""
from source_priority import replace_once


def install(source):
    old='def active_plan_window(start, research, legacy, raw, feedback, targets, actions, states, dispatch, config, audit):'
    source=replace_once(source,old,old[:-2]+', chronology, source_evidence, wire_evidence, mon_c, parent_c):')
    old="report['active_plan'] = active_plan_window(start, research, legacy, raw, feedback, targets, actions,\n                                                  data['state'], dispatch, config, audit)"
    source=replace_once(source,old,old[:-1]+", monitor['final_sample_chronology'], report['C_publications'], report['C_zero_FD'], monitor['C26'], parent['c26'])")
    where=source.index('    for axis in AXES:',source.index('def active_plan_window'))
    addition='''    overlaps=[]
    def active_or_raw_proved(axis,r):
        if r['target_active']:return True
        if axis!=3 or r['applied_target_sequence']!=0 or chronology['failure'] is not None:return False
        found=[x for x in chronology['rows']if x['sample']['feedback_count']==r['feedback_count']]
        if len(found)!=1:return False
        entry=found[0];e=entry['evidence'];rx=r['receive_time']
        if not e or not(start<=rx<end<=entry['callback']<=e['proved_at']<=end+.004 and 0<=entry['callback']-rx<.020):return False
        if not all(entry['sample'][k]==r[k]for k in entry['sample']):return False
        if not('_raw'in r and r['_status']==1 and e['raw']['data']==r['_raw']['data_hex'] and abs(e['raw']['time']-rx)<=1e-9 and rx<=e['raw']['observed']<=e['proved_at']):return False
        prior=[x for x in actions[3]if x['_time']<=rx]
        if not prior:return False
        latest=prior[-1]
        if not(latest['_kind']=='MIT' and latest['_codes']!=ZERO and bool(latest['_compatible_sequences']) and 0<=rx-latest['_time']<.020):return False
        if not(e['active_tx']['time']==latest['_time'] and e['active_tx']['data']==latest['data_hex'] and latest['_time']<=e['active_tx']['observed']<=e['proved_at']):return False
        zero=wire_evidence['first_raw_zero']
        if not(end<=source_evidence['source_request']<=zero<=end+.004 and e['first_zero']['time']==zero and e['first_zero']['data']=='7fff7ff0000007ff' and zero<=e['first_zero']['observed']<=e['proved_at']):return False
        if any(x['_kind']=='FD' or x['_kind']=='FC' or x['_kind']=='MIT'and x['_codes']==ZERO for x in actions[3]if rx<=x['_time']<zero):return False
        def source_stamp(row):
            if 'source_stamp_ns'in row:return row['source_stamp_ns']
            stamp=row['header']['stamp'];return stamp['sec']*1000000000+stamp['nanosec']
        for proof in (mon_c,parent_c):
            req,ack=proof['neutral_request'],proof['neutral_reply']
            if not(req and ack and req['client_id']==ack['client_id']==config['c_source'] and req['kind']==ack['kind']==2 and req['operation']==10 and req['valid_for']==.05 and req['request_id']==ack['request_id']==source_evidence['source_request_id'] and ack['success'] is True and end<=req['observed_at']<=end+.004 and end<=ack['observed_at']<=end+.004 and source_stamp(req)<=source_stamp(ack)):return False
        # Recompute from the original request, independent of the online claim.
        req=mon_c['neutral_request']
        try:
            stamp,current,before,after=(req[k]for k in('source_stamp_ns','source_now_ns','source_clock_before_ns','source_clock_after_ns'))
            if not all(type(v)is int and v>0 for v in(stamp,current,before,after)):return False
            age=current-stamp
            if not(0<=age<20000000 and 0<=after-before<=50000 and after*1e-9<=e['proved_at']):return False
            interval=dict(lower=(before-age)*1e-9,upper=(after-age)*1e-9,uncertainty_ns=after-before)
        except (KeyError,TypeError,ValueError):return False
        if not(e.get('source_publication_interval')==interval and interval['lower']<=zero and interval['upper']>=end and e['source_publication']==(interval['lower']+interval['upper'])/2):return False
        if not(e['source_request_seen']==req['observed_at'] and e['source_ack_seen']==mon_c['neutral_reply']['observed_at']):return False
        overlaps.append(dict(receive=rx,callback=entry['callback'],count=r['feedback_count'],raw=r['_raw']['data_hex'],proved_at=e['proved_at'],zero=zero,tag='sampled CAN chronology with timely independent source witnesses'))
        return True
    result['transition_bound_rows']=overlaps
'''
    source=source[:where]+addition+source[where:]
    source=replace_once(source,"all('_raw' in r and r['_status'] == 1 and r['target_active'] for r in\n                held_rows(feedback[axis], start, end, 'receive_time'))", "all('_raw' in r and r['_status'] == 1 and active_or_raw_proved(axis,r) for r in\n                held_rows(feedback[axis], start, end, 'receive_time'))")
    where=source.index('    return result',source.index("result['transition_bound_rows']"))
    addition="""    audit.require(len(overlaps)==len(chronology['rows']) and len(overlaps)<=2,'unmatched_or_excess_final_metadata_rows')
    if len(overlaps)==2:audit.require(overlaps[1]['count']==overlaps[0]['count']+1 and overlaps[0]['receive']<overlaps[1]['receive'],'nonconsecutive_final_metadata_rows')
"""
    return source[:where]+addition+source[where:]
