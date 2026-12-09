"""Saved-only raw-frame review of the finite source-expiry brake hypothesis."""
import csv
import math
from pathlib import Path


def review_brake(folder, config, result, commands, decode):
    assert config['offline_only'] and config['candidate_direct_a_max_rise']==40
    controlled=config.get('controlled_stop_profile','none')
    assert controlled in ('none','native80_14','momentum20')
    momentum=controlled=='momentum20'
    policy_trigger=controlled!='none' and config.get('controlled_stop_trigger')=='policy_brake'
    window=16000 if controlled!='none' else 448
    assert config['pause_source_tick']==-1 if policy_trigger else config['pause_source_tick']>0
    if controlled!='none':
        assert 'source_loss_brake_ticks'not in config and config['controlled_stop_ticks']==16000
        assert result['controlled_stop_profile']==controlled and result['controlled_stop_ticks']==window
        assert result.get('controlled_stop_trigger','source_expiry')==config.get('controlled_stop_trigger','source_expiry')
    else:assert config['source_loss_brake_ticks']==448
    profile=config.get('source_loss_brake_profile','historical_491_128')
    assert profile in ('historical_491_128','doubled_983_256','delay_80_14')
    doubled=profile=='doubled_983_256'
    delayed=profile=='delay_80_14'
    assert not delayed or (config.get('candidate_delay_profile')=='pulse80_14' and
                           config['candidate_c_damping_code']==config['candidate_c_brake_damping_code']==14)
    lag=config['source_loss_brake_dispatch_delay_ticks']
    assert type(lag) is int and lag in (0,128)
    folder=Path(folder)
    with (folder/'source-loss-brake.csv').open() as stream:
        rows=list(csv.DictReader(stream))
    with (folder/'source-loss-feedback.csv').open() as stream:
        samples=list(csv.DictReader(stream))
    raw={};last={}
    for row in samples:
        axis=int(row['axis']);sampled=float(row['sampled']);arrived=float(row['arrived'])
        tick=round(sampled*32000);key=(axis,tick)
        assert axis in (1,3) and key not in raw and tick%64==0
        assert tick>last.get(axis,-1);last[axis]=tick
        delay=config.get('a_feedback_delay_ticks',config['feedback_delay_ticks']) if axis==1 else config['feedback_delay_ticks']
        assert abs(arrived-sampled-delay/32000)<2e-12
        frame=bytes.fromhex(row['frame']);assert len(frame)==8 and frame[0]&15==axis and frame[0]>>4 in (0,1)
        q=(frame[1]*256+frame[2])*25/65535-12.5
        v=(frame[3]*16+(frame[4]>>4))*100/4095-50
        raw[key]=(arrived,q,v,frame[0]>>4)
    started=result['source_loss_brake_started']
    if started<0:
        assert not result['completed'] and not rows and result['source_loss_brake_rows']==0
        return rows,dict(started=False,hardware_admission=False)
    if policy_trigger:
        assert result['brake_tick']==len(commands)-1 and abs(started-commands[-1]['time'])<2e-12
    else:
        assert len(commands)==config['pause_source_tick']
        assert abs(started-commands[-1]['time']-.022)<2e-12
    expected=[(offset,axis) for offset in range(lag,window,64) for axis in (1,3)]
    assert len(rows)==result['source_loss_brake_rows']<=len(expected)
    duration=window/32000
    if result['completed'] or abs(result['fd_sent']-started-duration)<2e-12:
        assert len(rows)==len(expected) and abs(result['fd_sent']-started-duration)<2e-12
    max_full=0.
    for row,(offset,axis) in zip(rows,expected):
        decision,send,apply=map(float,(row['decision'],row['send'],row['apply']))
        assert int(row['axis'])==axis and abs(decision-started)<2e-12
        assert abs(send-started-offset/32000)<2e-12 and send<=result['fd_sent']+2e-12
        delay=config.get('a_command_delay_ticks',config['command_delay_ticks']) if axis==1 else config['command_delay_ticks']
        assert abs(apply-send-delay/32000)<2e-12
        phase=(offset-lag)//64
        bits,values=decode(row['frame'])
        expected_t=(2047 if phase%2 else 2048) if delayed else (((2045 if phase%2 else 2050) if doubled else (2046 if phase%2 else 2049)) if axis==1 else (2047 if phase%2 else 2048))
        expected_d=(80 if axis==1 else 14) if delayed else ((983 if doubled else 491) if axis==1 else (256 if doubled else 128))
        if momentum:
            paired=[]
            for other in (1,3):
                available=[(tick,value)for (a,tick),value in raw.items()if a==other and value[0]<=send+1e-12]
                _,value=max(available,key=lambda item:item[0]);assert value[3]==1 and 0<=send-value[0]<.020
                paired.append(value[2]+50/4095)
            ja,jc=.00321590732034782,.0029449522510387724
            common=(ja*paired[0]-jc*paired[1])/(ja+jc)
            requested=(-ja if axis==1 else jc)*20*common
            assert abs(float(row['common_velocity'])-common)<2e-14
            assert abs(float(row['requested_torque'])-requested)<2e-14
            assert bits[:4]==[32767,2047,0,0]
            if axis==3:
                expected_t=(2047 if phase%2 else 2048)if abs(requested)<1e-14 else math.floor((requested+10)*4095/20+.5)
                assert bits[4]==expected_t
            else:
                lower=math.floor((requested+10)*4095/20)
                assert bits[4]in (lower,lower+1)
        else:
            assert bits==[32767,2048 if phase%2 else 2047,0,expected_d,expected_t]
            if controlled!='none':
                assert float(row['common_velocity'])==0 and abs(float(row['requested_torque'])-values[4])<2e-14
        sampled=float(row['feedback_sample']);arrived,q,v,status=raw[axis,round(sampled*32000)]
        assert abs(float(row['feedback_arrived'])-arrived)<2e-12 and status==1
        assert q==float(row['q']) and v==float(row['v']) and 0<=send-arrived<.020
        full=values[3]*(values[1]-v)+values[4]
        assert abs(full-float(row['full']))<2e-12 and abs(full)<=.8
        max_full=max(max_full,abs(full))
    assert result['fd_sent']-started<=duration+2e-12
    assert result['disabled']-started<=duration+.006+2e-12
    checked=dict(started=True,decision=started,frames=len(rows),dispatch_lag_ms=lag/32,
                     profile=profile,
                     decision_to_FD_ms=(result['disabled']-started)*1000,
                     maximum_full_torque=max_full,raw_feedback_joined=True,
                     real_takeover_implemented=False,hardware_admission=False)
    if controlled!='none':
        endpoint=None
        if result['completed']:
            tails={axis:[v for v in rows if int(v['axis'])==axis and float(v['send'])>=result['fd_sent']-.1-1e-12]for axis in (1,3)}
            assert all(len(v)>=49 for v in tails.values())
            span=max(float(v['q'])for v in tails[3])-min(float(v['q'])for v in tails[3])
            speed={axis:max(abs(float(v['v'])+50/4095)for v in tail)for axis,tail in tails.items()}
            endpoint=dict(C_position_span=span,C_centered_speed=speed[3],A_centered_speed=speed[1],
                          passed=span<=2*25/65535 and max(speed.values())<=100/4095+1e-12)
        checked.update(controlled_stop_profile=controlled,maximum_duration_ms=duration*1000,endpoint=endpoint,
                       trigger='policy_brake' if policy_trigger else 'source_expiry',
                       old_20ms_stop_claim=False)
    return rows,checked
